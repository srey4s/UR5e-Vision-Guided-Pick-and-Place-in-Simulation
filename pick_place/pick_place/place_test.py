#!/usr/bin/env python3
"""
Place table test. For each slot: home -> hover above the slot -> lower
-> lift -> home.

    ros2 run pick_place place_test                 # all slots
    ros2 run pick_place place_test red_box         # just one item's slot
"""

import sys

import rclpy
from rclpy.utilities import remove_ros_args

from pick_place import scene
from pick_place.arm import TABLE_SEED, Arm


def main() -> int:
    rclpy.init()
    names = remove_ros_args(sys.argv)[1:] or list(scene.ITEMS)
    arm = Arm("place_test")
    results = {}
    try:
        if not arm.add_scene():
            return 1
        results["home"] = arm.home()
        for name in names:
            hover, quat = scene.pre_place_pose(name)
            place, _ = scene.place_pose(name)
            arm.log.info(f"[{name}] slot")
            results[f"{name} pre_place"] = ok = arm.to_pose_near(hover, quat, seed=TABLE_SEED)
            if ok:
                results[f"{name} lower"] = ok = arm.to_pose(place, quat, cartesian=True)
            if ok:
                results[f"{name} lift"] = arm.to_pose(hover, quat, cartesian=True)
            arm.home()
    except KeyboardInterrupt:
        arm.log.warn("Interrupted")
    finally:
        arm.log.info("===== results =====")
        for step, ok in results.items():
            arm.log.info(f"{step:22s} {'OK' if ok else 'FAILED'}")
        arm.close()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if results and all(results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
