#!/usr/bin/env python3
"""
Detach all items from the gripper when the simulation starts.

Gazebo's DetachableJoint starts in the attached state, so every item is fixed
to the gripper when the robot spawns. This node keeps sending detach for each
item until it reports "detached", then exits. Started by sim.launch.py.
"""

import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Empty, String

from pick_place import scene

PERIOD_SEC = 0.1
GIVE_UP_SEC = 300.0


def main() -> int:
    rclpy.init()
    node = Node("release_items")
    log = node.get_logger()
    pending = set(scene.ITEMS)
    pubs = {}
    for item in scene.ITEMS:
        pubs[item] = node.create_publisher(Empty, scene.gripper_topic(item, "detach"), 10)

        def on_state(msg, item=item):
            if msg.data == "detached" and item in pending:
                pending.discard(item)
                log.info(f"{item}: detached from the gripper")
        node.create_subscription(String, scene.gripper_topic(item, "state"), on_state, 10)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    start = time.monotonic()
    rc = 0
    try:
        while pending:
            if time.monotonic() - start > GIVE_UP_SEC:
                log.error(f"gave up: still attached (or no state seen): {sorted(pending)}")
                rc = 1
                break
            for item in pending:
                pubs[item].publish(Empty())
            executor.spin_once(timeout_sec=PERIOD_SEC)
        else:
            log.info("all items detached: the shelf is ready")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
