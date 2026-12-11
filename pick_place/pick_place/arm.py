"""
Arm wrapper around pymoveit2: motion commands and planning scene updates.
Used by the orchestrator and the test scripts.
"""

import time
from threading import Thread

from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from shape_msgs.msg import SolidPrimitive

from pymoveit2 import MoveIt2
from pymoveit2.robots import ur

from pick_place import scene

# Joint angles (rad): shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3
HOME_JOINTS = [0.0, -2.0, 2.0, -3.14, -1.57, 1.57]  # arm pulled back, tool facing the shelf
TABLE_SEED = scene.TABLE_SEED
MOTION_TIMEOUT_SEC = 30.0
SCENE_PADDING = 0.01   # safety margin added to the shelf and table in MoveIt

# Minimum fraction of a Cartesian path that must be valid. With the default (0.0)
# pymoveit2 would execute a partial path and still report success.
CARTESIAN_MIN_FRACTION = 0.95


class Arm:
    def __init__(self, node_name: str):
        self.node = Node(
            node_name,
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.log = self.node.get_logger()

        # Spin callbacks in the background so motion calls can block.
        self._executor = MultiThreadedExecutor(4)
        self._executor.add_node(self.node)
        self._spin_thread = Thread(target=self._executor.spin, daemon=True)
        self._spin_thread.start()

        self.moveit2 = MoveIt2(
            node=self.node,
            joint_names=ur.joint_names(),
            base_link_name=ur.base_link_name(),
            end_effector_name=ur.end_effector_name(),
            group_name=ur.MOVE_GROUP_ARM,
            callback_group=ReentrantCallbackGroup(),
        )
        self.moveit2.allowed_planning_time = 5.0   # pymoveit2 default is 0.5 s
        self.moveit2.num_planning_attempts = 5
        self.moveit2.max_velocity = 0.3
        self.moveit2.max_acceleration = 0.3

        # Attach/detach uses the service so each change is applied before the next one.
        self._scene_client = self.node.create_client(
            ApplyPlanningScene, "/apply_planning_scene", callback_group=ReentrantCallbackGroup()
        )
        self.attached = set()   # items currently attached to the gripper in MoveIt

    # ---- motion ------------------------------------------------------------
    def home(self) -> bool:
        self.log.info("-> home")
        if not self.moveit2.move_to_configuration(HOME_JOINTS, timeout_sec=MOTION_TIMEOUT_SEC):
            return False
        return self.moveit2.wait_until_executed(timeout_sec=MOTION_TIMEOUT_SEC)

    def to_pose(self, position, quat_xyzw, cartesian: bool = False) -> bool:
        pos = [round(v, 3) for v in position]
        self.log.info(f"-> pose {pos} cartesian={cartesian}")
        if not self.moveit2.move_to_pose(
            position=position,
            quat_xyzw=quat_xyzw,
            cartesian=cartesian,
            cartesian_fraction_threshold=CARTESIAN_MIN_FRACTION if cartesian else 0.0,
            timeout_sec=MOTION_TIMEOUT_SEC,
        ):
            return False
        return self.moveit2.wait_until_executed(timeout_sec=MOTION_TIMEOUT_SEC)

    def solve_ik(self, position, quat_xyzw, seed):
        """Joint angles for a tool0 pose, using `seed` as the IK starting point."""
        js = self.moveit2.compute_ik(
            position=position, quat_xyzw=quat_xyzw, start_joint_state=seed, timeout_sec=5.0
        )
        if js is None:
            return None
        by_name = dict(zip(js.name, js.position))
        return [by_name[n] for n in ur.joint_names()]

    def to_pose_near(self, position, quat_xyzw, seed) -> bool:
        """
        Move to a pose by solving IK near `seed` and planning to those joints.
        This avoids MoveIt picking an IK solution far from the current pose.
        """
        joints = self.solve_ik(position, quat_xyzw, seed)
        if joints is None:
            self.log.warn("IK found no collision-free solution near the seed; trying a plain pose goal")
            return self.to_pose(position, quat_xyzw)
        self.log.info(f"-> joints {[round(j, 2) for j in joints]} (IK for {[round(v, 3) for v in position]})")
        if not self.moveit2.move_to_configuration(joints, timeout_sec=MOTION_TIMEOUT_SEC):
            return False
        return self.moveit2.wait_until_executed(timeout_sec=MOTION_TIMEOUT_SEC)

    # ---- planning scene ----------------------------------------------------
    def _wait_for_move_group_subscriber(self, timeout_sec: float = 10.0) -> bool:
        # Collision objects sent before move_group subscribes are lost.
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if self.node.count_subscribers("/collision_object") > 0:
                return True
            time.sleep(0.1)
        return False

    def add_item(self, name, centre) -> None:
        """Add or move an item in the MoveIt scene."""
        item = scene.ITEMS[name]
        if item["shape"] == "box":
            self.moveit2.add_collision_box(
                id=name, size=item["size"], position=centre, quat_xyzw=scene.IDENTITY
            )
        else:
            self.moveit2.add_collision_cylinder(
                id=name,
                height=item["length"],
                radius=item["radius"],
                position=centre,
                quat_xyzw=scene.IDENTITY,
            )

    def remove_item(self, name) -> None:
        self.moveit2.remove_collision_object(id=name)

    def add_scene(self, include_items: bool = True) -> bool:
        if not self._wait_for_move_group_subscriber():
            self.log.error("move_group is not subscribed to /collision_object")
            return False
        # Remove anything left attached from a previous run.
        self.clear_attached()
        p = 2 * SCENE_PADDING
        for name, size, centre in scene.static_boxes():
            self.moveit2.add_collision_box(
                id=name,
                size=(size[0] + p, size[1] + p, size[2] + p),
                position=centre,
                quat_xyzw=scene.IDENTITY,
            )
        if include_items:
            for name in scene.ITEMS:
                self.add_item(name, scene.item_center(name))
        time.sleep(1.0)
        self.log.info("Planning scene: shelf + table" + (" + items" if include_items else "") + " added")
        return True

    # ---- held items ----------------------------------------------------------
    def _apply_scene(self, diff: PlanningScene, what: str, timeout_sec: float = 5.0) -> bool:
        if not self._scene_client.wait_for_service(timeout_sec=timeout_sec):
            self.log.error("/apply_planning_scene is not available (is move_group running?)")
            return False
        future = self._scene_client.call_async(ApplyPlanningScene.Request(scene=diff))
        deadline = time.monotonic() + timeout_sec
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        ok = future.done() and future.result() is not None and future.result().success
        if not ok:
            self.log.error(f"planning scene update failed: {what}")
        return ok

    def _item_object(self, name, centre, operation=CollisionObject.ADD) -> CollisionObject:
        item = scene.ITEMS[name]
        co = CollisionObject()
        co.header.frame_id = ur.base_link_name()
        co.id = name
        co.operation = operation
        if operation == CollisionObject.REMOVE:
            return co
        prim = SolidPrimitive()
        if item["shape"] == "box":
            prim.type = SolidPrimitive.BOX
            prim.dimensions = [float(v) for v in item["size"]]
        else:
            prim.type = SolidPrimitive.CYLINDER
            prim.dimensions = [float(item["length"]), float(item["radius"])]
        co.primitives = [prim]
        co.primitive_poses = [Pose()]
        co.pose.position.x, co.pose.position.y, co.pose.position.z = (float(v) for v in centre)
        co.pose.orientation.w = 1.0
        return co

    def attach_item(self, name, centre) -> bool:
        """Attach the item (currently at `centre`) to the gripper in MoveIt."""
        aco = AttachedCollisionObject()
        aco.link_name = scene.GRIPPER_TIP_LINK
        aco.object = self._item_object(name, centre)
        aco.touch_links = [scene.GRIPPER_LINK, scene.GRIPPER_TIP_LINK]
        diff = PlanningScene(is_diff=True)
        diff.robot_state.is_diff = True
        diff.robot_state.attached_collision_objects = [aco]
        ok = self._apply_scene(diff, f"attach {name}")
        if ok:
            self.attached.add(name)
        return ok

    def _detach_from_robot(self, name) -> bool:
        aco = AttachedCollisionObject()
        aco.link_name = scene.GRIPPER_TIP_LINK
        aco.object = self._item_object(name, None, CollisionObject.REMOVE)
        diff = PlanningScene(is_diff=True)
        diff.robot_state.is_diff = True
        diff.robot_state.attached_collision_objects = [aco]
        ok = self._apply_scene(diff, f"detach {name}")
        self.attached.discard(name)
        return ok

    def _set_world_object(self, co: CollisionObject, what: str) -> bool:
        diff = PlanningScene(is_diff=True)
        diff.world.collision_objects = [co]
        return self._apply_scene(diff, what)

    def detach_item(self, name, final_centre) -> bool:
        """Detach the item and put it back in the scene at `final_centre`."""
        if not self._detach_from_robot(name):
            return False
        return self._set_world_object(self._item_object(name, final_centre), f"place {name}")

    def drop_item(self, name) -> bool:
        """Detach the item and remove it from the scene (used after a failure)."""
        self._detach_from_robot(name)
        return self._set_world_object(self._item_object(name, None, CollisionObject.REMOVE), f"remove {name}")

    def clear_attached(self) -> bool:
        """Detach all objects from the robot."""
        aco = AttachedCollisionObject()
        aco.object.operation = CollisionObject.REMOVE
        diff = PlanningScene(is_diff=True)
        diff.robot_state.is_diff = True
        diff.robot_state.attached_collision_objects = [aco]
        self.attached.clear()
        return self._apply_scene(diff, "clear attached objects")

    # ---- shutdown ----------------------------------------------------------
    def close(self) -> None:
        self._executor.shutdown()
        self._spin_thread.join(timeout=2.0)
        self.moveit2.destroy()
        self.node.destroy_node()
