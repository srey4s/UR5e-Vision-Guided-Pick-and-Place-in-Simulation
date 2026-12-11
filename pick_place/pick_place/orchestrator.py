#!/usr/bin/env python3
"""
Orchestrator node. Receives orders on /order, runs the behaviour tree and
publishes progress on /order_status.

    ros2 run pick_place orchestrator

    ros2 topic pub --once /order std_msgs/msg/String "data: 'red_box'"
    ros2 topic pub --once /order std_msgs/msg/String "data: 'red_box, yellow_can'"
    ros2 topic echo /order_status

Orders are comma-separated item names. Unknown names are rejected.

Options for testing:

    ros2 run pick_place orchestrator --ros-args -p locate:=scene     # positions from scene.py
    ros2 run pick_place orchestrator --ros-args -p gripper:=none     # no gripper
"""

import collections
import time

import py_trees
import rclpy
from std_msgs.msg import String

from pick_place import scene
from pick_place.arm import Arm
from pick_place.gripper import SuctionGripper
from pick_place.perception import Camera
from pick_place.tree import PlaceholderGripper, build_tree, locate_from_scene

TICK_PERIOD_SEC = 0.1


def main() -> int:
    rclpy.init()
    arm = Arm("orchestrator")
    status_pub = arm.node.create_publisher(String, "/order_status", 10)

    def report(text: str) -> None:
        arm.log.info(text)
        status_pub.publish(String(data=text))

    orders = collections.deque()

    def on_order(msg: String) -> None:
        names = [n.strip() for n in msg.data.split(",") if n.strip()]
        accepted = []
        for name in names:
            if name in scene.ITEMS:
                accepted.append(name)
            else:
                report(f"REJECTED unknown item '{name}' (known: {', '.join(scene.ITEMS)})")
        if accepted:
            # Report before queuing, otherwise the tree may start the item first.
            report(f"ORDER accepted: {', '.join(accepted)} | queue: {list(orders) + accepted}")
            orders.extend(accepted)

    arm.node.create_subscription(String, "/order", on_order, 10)

    mode = arm.node.declare_parameter("locate", "camera").value
    if mode == "scene":
        locate = locate_from_scene
    else:
        camera = Camera(arm.node)

        def locate(item):
            centre = camera.locate(item)
            if centre is None:
                return None
            # Update the item's position in MoveIt to match the camera.
            arm.add_item(item, centre)
            report("{}: seen at ({:.3f}, {:.3f}, {:.3f})".format(item, *centre))
            return centre
    arm.log.info(f"LOCATE uses: {mode}")

    gripper_mode = arm.node.declare_parameter("gripper", "suction").value
    gripper = PlaceholderGripper() if gripper_mode == "none" else SuctionGripper(arm.node)
    arm.log.info(f"gripper: {gripper_mode}")

    root = build_tree(arm, report, orders, locate=locate, gripper=gripper)
    tree = py_trees.trees.BehaviourTree(root)
    rc = 0
    try:
        if not arm.add_scene():
            return 1
        # In case a previous run stopped while holding an item.
        gripper.release_all()
        if not arm.home():
            report("WARN: could not reach HOME at startup")
        arm.log.info("Behaviour tree:\n" + py_trees.display.unicode_tree(root))
        report("READY")
        while rclpy.ok():
            tree.tick()
            time.sleep(TICK_PERIOD_SEC)
    except KeyboardInterrupt:
        arm.log.info("Shutting down")
    finally:
        arm.close()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
