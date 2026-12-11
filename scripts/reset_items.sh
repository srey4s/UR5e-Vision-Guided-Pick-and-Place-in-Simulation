#!/bin/bash
# Puts the four items back on the shelf without restarting the simulation.
# Use it between runs. Only run it when the gripper isn't holding anything.
# Don't use Gazebo's Reset button for this, it breaks MoveIt.
#
# The positions come from scene.py, so source the workspace first.

positions=$(python3 -c '
from pick_place import scene
for name in scene.ITEMS:
    x, y, z = scene.item_center(name)
    print(name, x, y, z + 0.001)  # 1 mm up so the item does not start inside the board
') || { echo "Could not read scene.py. Did you source ~/pick_ws/install/setup.bash?"; exit 1; }

while read -r name x y z; do
  echo "Moving $name to $x $y $z"
  gz service -s /world/shelf_world/set_pose \
    --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
    --req "name: \"$name\", position: {x: $x, y: $y, z: $z}, orientation: {w: 1}"
done <<< "$positions"
