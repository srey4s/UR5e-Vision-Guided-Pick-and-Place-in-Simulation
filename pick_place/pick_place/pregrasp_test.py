#!/usr/bin/env python3
"""
Move to every item's pre-grasp pose with the shelf in the planning scene,
returning home in between.

    ros2 run pick_place pregrasp_test                 # all items
    ros2 run pick_place pregrasp_test red_box         # just one
"""

import sys

import rclpy
from rclpy.utilities import remove_ros_args

from pick_place import scene
from pick_place.arm import Arm


def main() -> int:
    rclpy.init()
    names = remove_ros_args(sys.argv)[1:] or list(scene.ITEMS)
    arm = Arm("pregrasp_test")
    results = {}
    try:
        if not arm.add_scene():
            return 1
        results["home"] = arm.home()
        for name in names:
            position, quat = scene.pre_grasp_pose(name)
            arm.log.info(f"[{name}] pre-grasp")
            results[name] = arm.to_pose(position, quat)
            arm.home()
    except KeyboardInterrupt:
        arm.log.warn("Interrupted")
    finally:
        arm.log.info("===== results =====")
        for name, ok in results.items():
            arm.log.info(f"{name:12s} {'OK' if ok else 'FAILED'}")
        arm.close()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if results and all(results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
