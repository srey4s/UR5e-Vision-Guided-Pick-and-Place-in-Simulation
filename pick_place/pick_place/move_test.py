#!/usr/bin/env python3
"""
Basic motion test: move the UR5e through a few target poses.

    ros2 run pick_place move_test

Poses are tool0 in base_link (metres, quaternion x, y, z, w).
"""

from threading import Thread

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from pymoveit2 import MoveIt2
from pymoveit2.robots import ur

# Joint angles (rad), order: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3
HOME_JOINTS = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]

# Gripper orientations
DOWN = [0.0, 1.0, 0.0, 0.0]          # tool pointing down
FORWARD = [0.0, 0.7071, 0.0, 0.7071]  # tool pointing along +X

# (name, position [x, y, z], quat_xyzw)
TARGETS = [
    ("down_left", [0.40, 0.20, 0.40], DOWN),
    ("down_right", [0.40, -0.20, 0.40], DOWN),
    ("front_mid", [0.45, 0.00, 0.45], FORWARD),
    ("front_low", [0.45, 0.00, 0.25], FORWARD),
]

MOTION_TIMEOUT_SEC = 30.0


def main() -> int:
    rclpy.init()
    node = Node(
        "move_test",
        parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
    )
    log = node.get_logger()

    # Spin in a background thread so the main thread can wait for motions.
    executor = MultiThreadedExecutor(2)
    executor.add_node(node)
    spin_thread = Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    moveit2 = MoveIt2(
        node=node,
        joint_names=ur.joint_names(),
        base_link_name=ur.base_link_name(),      # "base_link"
        end_effector_name=ur.end_effector_name(),  # "tool0"
        group_name=ur.MOVE_GROUP_ARM,            # "ur_manipulator"
        callback_group=ReentrantCallbackGroup(),
    )
    # default planning time (0.5 s) is too short here
    moveit2.allowed_planning_time = 5.0
    moveit2.num_planning_attempts = 5
    moveit2.max_velocity = 0.3
    moveit2.max_acceleration = 0.3

    def go_home() -> bool:
        log.info("-> home (joint goal)")
        if not moveit2.move_to_configuration(HOME_JOINTS, timeout_sec=MOTION_TIMEOUT_SEC):
            return False
        return moveit2.wait_until_executed(timeout_sec=MOTION_TIMEOUT_SEC)

    def go_pose(name, position, quat_xyzw) -> bool:
        log.info(f"-> {name}: position={position} quat_xyzw={quat_xyzw}")
        if not moveit2.move_to_pose(
            position=position, quat_xyzw=quat_xyzw, timeout_sec=MOTION_TIMEOUT_SEC
        ):
            return False
        return moveit2.wait_until_executed(timeout_sec=MOTION_TIMEOUT_SEC)

    results = {}
    try:
        results["home"] = go_home()
        for name, position, quat in TARGETS:
            results[name] = go_pose(name, position, quat)
            go_home()
    except KeyboardInterrupt:
        log.warn("Interrupted")
    finally:
        log.info("===== results =====")
        for name, ok in results.items():
            log.info(f"{name:12s} {'OK' if ok else 'FAILED'}")
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        moveit2.destroy()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return 0 if results and all(results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
