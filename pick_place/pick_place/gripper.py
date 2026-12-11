"""
Suction gripper control.

Suction is simulated with one Gazebo DetachableJoint per item (see make_robot.py).
Publishing on /gripper/<item>/attach fixes the item to the gripper and
/gripper/<item>/detach releases it. The plugin reports "attached" or "detached"
on /gripper/<item>/state.

Commands are re-sent until the state confirms them, since a message sent before
the bridge is connected is lost. Repeated commands are ignored by the plugin.
"""

import threading
import time

from rclpy.callback_groups import ReentrantCallbackGroup
from std_msgs.msg import Empty, String

from pick_place import scene

RESEND_PERIOD_SEC = 0.2
CONFIRM_TIMEOUT_SEC = 3.0


class SuctionGripper:
    def __init__(self, node, items=None):
        self.node = node
        self.log = node.get_logger()
        self.items = list(items or scene.ITEMS)
        self.held = None          # item currently held, if any
        self.state = {}           # last reported state per item
        self._changed = threading.Condition()
        group = ReentrantCallbackGroup()
        self._pub = {}
        for item in self.items:
            for what in ("attach", "detach"):
                self._pub[item, what] = node.create_publisher(Empty, scene.gripper_topic(item, what), 10)
            node.create_subscription(
                String, scene.gripper_topic(item, "state"),
                lambda msg, item=item: self._on_state(item, msg.data), 10, callback_group=group,
            )

    def _on_state(self, item, text):
        with self._changed:
            self.state[item] = text
            self._changed.notify_all()
        self.log.info(f"gripper: {item} {text}")

    def _request(self, item, what, want, timeout=CONFIRM_TIMEOUT_SEC) -> bool:
        """Send attach/detach until the state topic reports `want`."""
        with self._changed:
            self.state.pop(item, None)
        pub = self._pub[item, what]
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            pub.publish(Empty())
            with self._changed:
                self._changed.wait_for(lambda: self.state.get(item) == want, timeout=RESEND_PERIOD_SEC)
                if self.state.get(item) == want:
                    return True
        if pub.get_subscription_count() == 0:
            self.log.error(f"gripper: nobody subscribes to {scene.gripper_topic(item, what)} "
                           "(is the gripper bridge in sim.launch.py running?)")
        else:
            self.log.error(f"gripper: no '{want}' on {scene.gripper_topic(item, 'state')} "
                           f"within {timeout:.0f} s (is the DetachableJoint plugin in the robot?)")
        return False

    # ---- used by the behaviour tree ------------------------------------------
    def grasp(self, item) -> bool:
        """Turn suction on for `item`."""
        if not self._request(item, "attach", "attached"):
            return False
        self.held = item
        return True

    def release(self, item) -> bool:
        """Turn suction off for `item`."""
        ok = self._request(item, "detach", "detached")
        if ok:
            self.held = None
        return ok

    def release_all(self) -> None:
        """Release all items without waiting for confirmation (used at startup)."""
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and any(
            self._pub[item, "detach"].get_subscription_count() == 0 for item in self.items
        ):
            time.sleep(0.1)
        for _ in range(3):
            for item in self.items:
                self._pub[item, "detach"].publish(Empty())
            time.sleep(0.1)
        self.held = None
