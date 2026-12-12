# UR5e pick and place in Gazebo

A UR5e arm in Gazebo picks items off a shelf and puts them on a table when you
send it an order. A camera above the scene finds each item by its colour, MoveIt
plans the arm motions, a suction gripper picks the item up, and a behaviour tree
(py_trees) runs the whole sequence.

There are four items: `red_box`, `blue_can`, `green_box` and `yellow_can`.
Each one has a square of the same colour on the table where it gets placed.

Everything is in Python.

## What you need

- Ubuntu 24.04
- ROS 2 Jazzy
- 8–16 GB of RAM. No GPU needed.

## Install

```bash
sudo apt update
sudo apt install ros-jazzy-ur ros-jazzy-ur-simulation-gz ros-jazzy-moveit \
  ros-jazzy-ros-gz ros-jazzy-pymoveit2 ros-jazzy-py-trees python3-opencv
```

(If you use rosdep, `rosdep install --from-paths src --ignore-src -y` from the
workspace folder installs the same things.)

## Get the code and build

```bash
mkdir -p ~/pick_ws/src
cd ~/pick_ws/src
git clone https://github.com/srey4s/UR5e-Vision-Guided-Pick-and-Place-in-Simulation.git
cd ~/pick_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Every new terminal needs the two `source` lines, or add them to `~/.bashrc`.

## Run it

Use four terminals.
Every new terminal needs the two `source` lines, or add them to `~/.bashrc`.

**Terminal 1: start the simulation** (Gazebo, MoveIt, RViz, camera, gripper)

```bash
ros2 launch pick_bringup sim.launch.py
```

Wait until RViz says "You can start planning now!". In Gazebo you should see the
arm standing up, the shelf with the four items, and the grey table to the
robot's right.

**Terminal 2: start the orchestrator**

```bash
ros2 run pick_place orchestrator
```

Wait for `READY`.

**Terminal 3: watch the progress**

```bash
ros2 topic echo /order_status
```

**Terminal 4: send an order**

```bash
ros2 topic pub --once /order std_msgs/msg/String "data: 'red_box'"
```

You can send more than one item, separated by commas:

```bash
ros2 topic pub --once /order std_msgs/msg/String "data: 'red_box, blue_can, green_box, yellow_can'"
```

The arm goes to the shelf, picks the item with the suction cup, carries it to the
table and puts it on its coloured square. Terminal 3 prints each step
(`LOCATE`, `PRE_GRASP`, `APPROACH`, `GRASP`, ...) and then `DONE`. If you send
a name that doesn't exist, it says `REJECTED`. If a step fails, it prints
`FAILED at <step>`, puts down anything it's holding, goes home and carries on
with the next item.

### Options

```bash
ros2 run pick_place orchestrator --ros-args -p locate:=scene    # use the positions in scene.py instead of the camera
ros2 run pick_place orchestrator --ros-args -p gripper:=none    # run the motions without the gripper
```

## Checks

These are smaller tests I used while building it. Run them with the simulation
running (and without the orchestrator).

```bash
ros2 run pick_place camera_check     # finds every item with the camera and compares with scene.py, saves images to ~/camera_check/
ros2 run pick_place move_test        # moves the arm through a few poses
ros2 run pick_place pregrasp_test    # moves in front of every item on the shelf
ros2 run pick_place place_test       # hovers over every table slot, lowers and lifts
```

## Helper scripts

Run these from the repo folder.

- `scripts/kill_sim.sh` stops everything the simulation left running. On WSL,
  Ctrl+C doesn't always stop it all and the next launch then fails. To restart:
  Ctrl+C in terminal 1, run this, then launch again.
- `scripts/reset_items.sh` puts the items back on the shelf without restarting.
  Source the workspace first, and only use it when the gripper isn't holding
  anything.

## What's in the repo

- `pick_bringup`: starts the simulation. The launch file, the Gazebo world and
  the robot description (UR5e + suction gripper).
- `pick_place`: the Python code. Orchestrator, behaviour tree, camera detection,
  gripper, arm motions, the tests above, and `scene.py`, which has all the
  sizes and positions.

The world and robot files are generated from `scene.py`, so don't edit them by
hand. Change `scene.py`, then regenerate and rebuild:

```bash
ros2 run pick_place make_world ~/pick_ws/src/UR5e-Vision-Guided-Pick-and-Place-in-Simulation/pick_bringup/worlds/shelf.sdf
ros2 run pick_place make_robot ~/pick_ws/src/UR5e-Vision-Guided-Pick-and-Place-in-Simulation/pick_bringup/urdf/ur5e_suction.urdf.xacro
cd ~/pick_ws && colcon build --symlink-install
```
