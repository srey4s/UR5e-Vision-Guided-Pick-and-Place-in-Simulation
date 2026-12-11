"""
Behaviour tree for the pick-and-place sequence (py_trees).

The tree has no ROS code. The arm, gripper, locate and report functions are
passed in, so it can also be tested without the simulator.

    Root (Selector)
    ├── Work (Sequence)
    │   ├── NextItem                           take the next item from the queue
    │   └── DoItem (Selector)                  PickAndPlace, or Recover if it fails
    │       ├── PickAndPlace (Sequence)
    │       │   LOCATE → PRE_GRASP → APPROACH → GRASP → LIFT_OFF → RETREAT → CARRY
    │       │   → PRE_PLACE → PLACE → RELEASE → LIFT → HOME → Done
    │       └── Recover (Sequence)
    │           ReportFailure → RECOVER_RELEASE → RECOVER_HOME
    └── Idle                                   nothing to do

The tree is ticked at 10 Hz. Each step runs on a worker thread and returns
RUNNING until it finishes, so a tick never blocks.
"""

import threading
import time
import traceback

import py_trees
from py_trees.common import Access, Status

from pick_place import scene


# ---- Fallbacks (no camera / no gripper) --------------------------------------
def locate_from_scene(item):
    """Item position from scene.py instead of the camera."""
    return scene.item_center(item)


class PlaceholderGripper:
    """Gripper that does nothing. Used with `-p gripper:=none` for testing motions only."""

    held = None

    def grasp(self, item):
        time.sleep(0.5)
        return True

    def release(self, item):
        time.sleep(0.5)
        return True

    def release_all(self):
        pass


# ---- Behaviours -------------------------------------------------------------
class NextItem(py_trees.behaviour.Behaviour):
    """Take the next item from the order queue. Fails when the queue is empty."""

    def __init__(self, report):
        super().__init__("NextItem")
        self.report = report
        self.bb = self.attach_blackboard_client(name=self.name)
        self.bb.register_key(key="orders", access=Access.READ)
        self.bb.register_key(key="item", access=Access.WRITE)
        self.bb.register_key(key="target", access=Access.WRITE)

    def update(self):
        try:
            item = self.bb.orders.popleft()
        except IndexError:
            return Status.FAILURE
        self.bb.item = item
        self.bb.target = None
        self.report(f"{item}: START")
        return Status.SUCCESS


class Step(py_trees.behaviour.Behaviour):
    """
    Run `work(item, target)` in a thread and return RUNNING until it finishes.
    False or None means failure. If `writes_target` is set, the result is stored
    as the target for the next steps (used by LOCATE).
    """

    def __init__(self, name, work, report, writes_target=False):
        super().__init__(name)
        self.work = work
        self.report = report
        self.writes_target = writes_target
        self.bb = self.attach_blackboard_client(name=name)
        self.bb.register_key(key="item", access=Access.READ)
        self.bb.register_key(key="target", access=Access.WRITE if writes_target else Access.READ)
        self.bb.register_key(key="step", access=Access.WRITE)
        self._done = threading.Event()
        self._result = None
        self._started = 0.0

    def initialise(self):
        self.bb.step = self.name
        item, target = self.bb.item, self.bb.target
        self.report(f"{item}: {self.name}")
        self._done.clear()
        self._result = None
        self._started = time.monotonic()

        def run():
            try:
                self._result = self.work(item, target)
            except Exception:
                self.report(f"{item}: {self.name} raised\n{traceback.format_exc()}")
                self._result = None
            finally:
                self._done.set()

        threading.Thread(target=run, daemon=True).start()

    def terminate(self, new_status):
        if new_status == Status.INVALID:
            self.feedback_message = ""

    def update(self):
        if not self._done.is_set():
            return Status.RUNNING
        if self._result is None or self._result is False:
            self.feedback_message = f"failed after {time.monotonic() - self._started:.1f} s"
            return Status.FAILURE
        if self.writes_target:
            self.bb.target = self._result
        self.feedback_message = f"ok in {time.monotonic() - self._started:.1f} s"
        return Status.SUCCESS


class Report(py_trees.behaviour.Behaviour):
    """Report DONE or FAILED for the current item."""

    def __init__(self, name, report, failed, snapshot=None):
        super().__init__(name)
        self.report = report
        self.failed = failed
        self.snapshot = snapshot
        self.bb = self.attach_blackboard_client(name=name)
        self.bb.register_key(key="item", access=Access.READ)
        self.bb.register_key(key="step", access=Access.READ)

    def update(self):
        if self.failed:
            self.report(f"{self.bb.item}: FAILED at {self.bb.step}")
            if self.snapshot:
                self.report("tree at failure:\n" + self.snapshot())
        else:
            self.report(f"{self.bb.item}: DONE")
        return Status.SUCCESS


class Idle(py_trees.behaviour.Behaviour):
    """Waiting for orders."""

    def __init__(self, report):
        super().__init__("Idle")
        self.report = report

    def initialise(self):
        self.report("IDLE: waiting for /order")

    def update(self):
        return Status.RUNNING


# ---- Tree --------------------------------------------------------------------
def pick_place_steps(arm, locate, gripper):
    """
    List of (name, work(item, target), writes_target) for one item.
    `target` is the item centre found by LOCATE.

    The item is attached in MoveIt only after LIFT_OFF. While it still sits on
    the board it would count as a collision with the (padded) shelf.
    """
    def lift_off(item, c):
        if not arm.to_pose(*scene.lift_off_pose_at(c, item), cartesian=True):
            return False
        return arm.attach_item(item, scene.lifted(c))

    def carry(item, c):
        """
        Move in a straight line to the HOME tool pose before going to the table.
        This keeps the held item away from the shelf and the other items.
        """
        if not arm.to_pose(*scene.CARRY_POSE, cartesian=True):
            return False
        return arm.home()

    def release(item, c):
        if not gripper.release(item):
            return False
        return arm.detach_item(item, scene.place_center(item))

    return [
        ("LOCATE", lambda item, c: locate(item), True),
        ("PRE_GRASP", lambda item, c: arm.to_pose(*scene.pre_grasp_pose_at(c, item)), False),
        ("APPROACH", lambda item, c: arm.to_pose(*scene.grasp_pose_at(c, item), cartesian=True), False),
        ("GRASP", lambda item, c: gripper.grasp(item), False),
        ("LIFT_OFF", lift_off, False),
        ("RETREAT", lambda item, c: arm.to_pose(*scene.retreat_pose_at(c, item), cartesian=True), False),
        ("CARRY", carry, False),
        ("PRE_PLACE", lambda item, c: arm.to_pose_near(*scene.pre_place_pose(item), seed=scene.TABLE_SEED), False),
        ("PLACE", lambda item, c: arm.to_pose(*scene.place_pose(item), cartesian=True), False),
        ("RELEASE", release, False),
        ("LIFT", lambda item, c: arm.to_pose(*scene.pre_place_pose(item), cartesian=True), False),
        ("HOME", lambda item, c: arm.home(), False),
    ]


def recover_release(arm, gripper, report):
    """After a failure, release anything held so the next item starts clean."""
    def work(item, c):
        held = gripper.held
        if held is not None:
            gripper.release(held)
            report(f"{held}: dropped by recovery (re-order it to try again)")
        for name in list(arm.attached):
            arm.drop_item(name)
        return True
    return work


def build_tree(arm, report, orders, locate=locate_from_scene, gripper=None):
    """`orders` is a deque of item names filled by the /order callback."""
    gripper = gripper or PlaceholderGripper()

    init = py_trees.blackboard.Client(name="init")
    for key in ("orders", "item", "target", "step"):
        init.register_key(key=key, access=Access.WRITE)
    init.orders, init.item, init.target, init.step = orders, None, None, ""

    steps = [
        Step(name, work, report, writes_target=wt)
        for name, work, wt in pick_place_steps(arm, locate, gripper)
    ]
    pick_and_place = py_trees.composites.Sequence(
        "PickAndPlace", memory=True, children=steps + [Report("Done", report, failed=False)]
    )

    root = py_trees.composites.Selector("Root", memory=False)
    snapshot = lambda: py_trees.display.unicode_tree(root, show_status=True)  # noqa: E731
    recover = py_trees.composites.Sequence(
        "Recover",
        memory=True,
        children=[
            Report("ReportFailure", report, failed=True, snapshot=snapshot),
            Step("RECOVER_RELEASE", recover_release(arm, gripper, report), report),
            Step("RECOVER_HOME", lambda item, c: arm.home(), report),
        ],
    )
    do_item = py_trees.composites.Selector("DoItem", memory=True, children=[pick_and_place, recover])
    work = py_trees.composites.Sequence("Work", memory=True, children=[NextItem(report), do_item])
    root.add_children([work, Idle(report)])
    return root
