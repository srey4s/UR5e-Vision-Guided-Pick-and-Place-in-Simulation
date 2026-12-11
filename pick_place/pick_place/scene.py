"""
Scene geometry shared by every part of the project.

The Gazebo world, the robot description, the MoveIt planning scene and the
camera pose are all generated from the numbers in this file, so they always
match.

All coordinates are in base_link (same as the Gazebo world frame, since the
robot is spawned at the origin). Units are metres and radians.
"""

import math

# ---- Shelf (in front of the robot, +X) -------------------------------------
SHELF_X_FRONT = 0.55       # front edge of the shelf
SHELF_DEPTH = 0.30
SHELF_WIDTH = 0.80         # inner width, centred on y = 0
SHELF_HEIGHT = 0.90
BOARD_T = 0.02             # board / panel thickness
LEVELS = [0.30, 0.60]      # top-surface heights of the boards items stand on

# ---- Items -----------------------------------------------------------------
ITEM_X = SHELF_X_FRONT + 0.08   # item centres sit 8 cm behind the front edge

ITEMS = {
    "red_box":    {"shape": "box", "size": (0.05, 0.05, 0.10), "rgb": (0.9, 0.1, 0.1), "level": 0, "y": 0.15},
    "blue_can":   {"shape": "cylinder", "radius": 0.03, "length": 0.10, "rgb": (0.1, 0.2, 0.9), "level": 0, "y": -0.15},
    "green_box":  {"shape": "box", "size": (0.05, 0.05, 0.10), "rgb": (0.1, 0.8, 0.1), "level": 1, "y": 0.15},
    "yellow_can": {"shape": "cylinder", "radius": 0.03, "length": 0.10, "rgb": (0.9, 0.8, 0.1), "level": 1, "y": -0.15},
}

# ---- Place table (to the robot's right, -Y) ---------------------------------
# Each item has its own slot on the table.
TABLE_CENTER_XY = (0.0, -0.55)
TABLE_SIZE_XY = (0.45, 0.25)       # x (along the slots) by y (depth)
TABLE_TOP = 0.25                   # height of the table surface
PLACE_Y = -0.55                    # item centres sit mid-depth on the table
PLACE_SLOTS_X = {"red_box": -0.15, "blue_can": -0.05, "green_box": 0.05, "yellow_can": 0.15}
PRE_PLACE_HEIGHT = 0.10            # hover height above the place pose
# IK seed for poses over the table: HOME rotated -90 deg at the base.
# Seeding IK here keeps the arm in the elbow-up configuration.
TABLE_SEED = [-1.5708, -2.0, 2.0, -3.14, -1.57, 1.57]

# ---- Suction gripper on tool0 -------------------------------------------------
SUCTION_LENGTH = 0.12      # tool0 to the face of the suction cup
SUCTION_RADIUS = 0.025     # collision radius of the gripper
# The collision shape starts 1 cm after tool0 so it does not overlap wrist_3_link
# (otherwise MoveIt reports a self-collision in every pose).
SUCTION_COLLISION_START = 0.01
GRIPPER_MASS = 0.2         # kg
GRIPPER_LINK = "suction_gripper"
GRIPPER_TIP_LINK = "suction_tip"     # frame on the cup face, held items are attached here
# Gazebo merges fixed-joint links into wrist_3_link, so the gripper lives there.
GRIPPER_GZ_LINK = "wrist_3_link"

# Gap left between the cup and the item when grasping. Gazebo's DetachableJoint
# cannot attach two bodies that are touching.
GRASP_GAP = 0.005


def gripper_topic(item, what):
    """Topic for an item's suction joint. what = attach, detach or state."""
    return f"/gripper/{item}/{what}"


# ---- Grasp geometry ---------------------------------------------------------
PRE_GRASP_STANDOFF = 0.10       # stop this far in front of the item before approaching
LIFT_OFF = 0.03                 # lift the item off the board before backing out
RETREAT_STANDOFF = 0.17         # back out far enough that the item clears the shelf
PLACE_DROP = 0.02               # release the item slightly above the table
FORWARD = (0.0, 0.7071, 0.0, 0.7071)      # tool pointing along +X (towards the shelf)
FACING_TABLE = (0.5, 0.5, -0.5, 0.5)      # tool pointing along -Y (towards the table)
IDENTITY = (0.0, 0.0, 0.0, 1.0)
# tool0 pose at the HOME joint angles. Used as a waypoint between shelf and table.
CARRY_POSE = ((0.315, 0.133, 0.648), FORWARD)

# ---- Camera (fixed RGB-D above the robot's right side) ------------------------
# Position picked so that all four items are visible with the arm at HOME and the
# camera is out of the arm's reach.
CAMERA_POS = (0.30, -0.50, 1.00)
CAMERA_TARGET = (ITEM_X, 0.0, 0.50)   # middle of the shelf
CAMERA_HFOV = 1.047                   # 60 deg
CAMERA_WIDTH, CAMERA_HEIGHT = 640, 480
CAMERA_RATE_HZ = 2                    # low rate to keep CPU load down
CAMERA_NEAR, CAMERA_FAR = 0.10, 3.0
CAMERA_FRAME = "camera_link"                    # x forward, z up
CAMERA_OPTICAL_FRAME = "camera_optical_frame"   # z forward, x right, y down


def camera_rpy():
    """Roll, pitch, yaw that point the camera from CAMERA_POS at CAMERA_TARGET."""
    dx, dy, dz = (t - p for t, p in zip(CAMERA_TARGET, CAMERA_POS))
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))
    return (0.0, pitch, yaw)


def camera_fx():
    """Focal length in pixels for the configured field of view."""
    return CAMERA_WIDTH / (2.0 * math.tan(CAMERA_HFOV / 2.0))


def shelf_interior():
    """Box (min_xyz, max_xyz) where an item on the shelf can be.
    Detections outside it are ignored (e.g. items already on the table)."""
    lo = (SHELF_X_FRONT - 0.05, -SHELF_WIDTH / 2.0, LEVELS[0])
    hi = (SHELF_X_FRONT + SHELF_DEPTH, SHELF_WIDTH / 2.0, SHELF_HEIGHT)
    return lo, hi


def item_height(name):
    item = ITEMS[name]
    return item["size"][2] if item["shape"] == "box" else item["length"]


def item_center(name):
    """Centre of the item at its starting position on the shelf."""
    item = ITEMS[name]
    z = LEVELS[item["level"]] + item_height(name) / 2.0
    return (ITEM_X, item["y"], z)


def item_half_depth(name):
    """Distance from the item's front face to its centre."""
    item = ITEMS[name]
    return item["size"][0] / 2.0 if item["shape"] == "box" else item["radius"]


def reach(name):
    """Distance from tool0 to the centre of a held item."""
    return item_half_depth(name) + GRASP_GAP + SUCTION_LENGTH


def lifted(center):
    """Item centre after lifting it off the board."""
    x, y, z = center
    return (x, y, z + LIFT_OFF)


# The grasp poses take the item centre as input, so the centre found by the
# camera can be used. The name is needed for the item's size.
def grasp_pose_at(center, name):
    """tool0 pose with the suction cup just in front of the item."""
    x, y, z = center
    return (x - reach(name), y, z), FORWARD


def pre_grasp_pose_at(center, name):
    """tool0 pose in front of the item, outside the shelf."""
    (x, y, z), quat = grasp_pose_at(center, name)
    return (x - PRE_GRASP_STANDOFF, y, z), quat


def lift_off_pose_at(center, name):
    """Grasp pose raised by LIFT_OFF."""
    return grasp_pose_at(lifted(center), name)


def retreat_pose_at(center, name):
    """Lifted pose moved back out of the shelf."""
    (x, y, z), quat = lift_off_pose_at(center, name)
    return (x - RETREAT_STANDOFF, y, z), quat


def grasp_pose(name):
    return grasp_pose_at(item_center(name), name)


def pre_grasp_pose(name):
    return pre_grasp_pose_at(item_center(name), name)


def place_center(name):
    """Item centre when it stands on its slot on the table."""
    return (PLACE_SLOTS_X[name], PLACE_Y, TABLE_TOP + item_height(name) / 2.0)


def release_center(name):
    """Item centre at the moment it is released (PLACE_DROP above the slot)."""
    x, y, z = place_center(name)
    return (x, y, z + PLACE_DROP)


def place_pose(name):
    """tool0 pose that holds the item just above its slot."""
    x, y, z = release_center(name)
    return (x, y + reach(name), z), FACING_TABLE


def pre_place_pose(name):
    """Hover pose straight above place_pose."""
    (x, y, z), quat = place_pose(name)
    return (x, y, z + PRE_PLACE_HEIGHT), quat


def shelf_boxes():
    """Shelf parts as (name, size, centre) boxes."""
    cx = SHELF_X_FRONT + SHELF_DEPTH / 2.0
    boxes = []
    for i, top in enumerate(LEVELS):
        boxes.append((f"shelf_board_{i}", (SHELF_DEPTH, SHELF_WIDTH, BOARD_T), (cx, 0.0, top - BOARD_T / 2.0)))
    boxes.append(("shelf_top", (SHELF_DEPTH, SHELF_WIDTH, BOARD_T), (cx, 0.0, SHELF_HEIGHT - BOARD_T / 2.0)))
    side_y = SHELF_WIDTH / 2.0 + BOARD_T / 2.0
    for side, sign in (("left", 1.0), ("right", -1.0)):
        boxes.append((f"shelf_side_{side}", (SHELF_DEPTH, BOARD_T, SHELF_HEIGHT), (cx, sign * side_y, SHELF_HEIGHT / 2.0)))
    boxes.append((
        "shelf_back",
        (BOARD_T, SHELF_WIDTH + 2 * BOARD_T, SHELF_HEIGHT),
        (SHELF_X_FRONT + SHELF_DEPTH + BOARD_T / 2.0, 0.0, SHELF_HEIGHT / 2.0),
    ))
    return boxes


def table_boxes():
    """The place table as a single (name, size, centre) box."""
    cx, cy = TABLE_CENTER_XY
    sx, sy = TABLE_SIZE_XY
    return [("place_table", (sx, sy, TABLE_TOP), (cx, cy, TABLE_TOP / 2.0))]


def static_boxes():
    """Shelf and table."""
    return shelf_boxes() + table_boxes()
