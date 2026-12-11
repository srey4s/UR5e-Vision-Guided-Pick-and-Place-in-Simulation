#!/bin/bash
# Stops everything the simulation can leave running.
# On WSL, Ctrl+C doesn't always stop every process the launch started,
# and the leftovers make the next launch fail. Run this before relaunching.

for name in "gz sim" move_group rviz2 robot_state_publisher parameter_bridge \
            spawner static_transform_publisher release_items orchestrator; do
  pkill -9 -f "$name"
done

# Forget the old list of nodes so `ros2 node list` doesn't show ghosts
ros2 daemon stop > /dev/null 2>&1
sleep 1

echo "Still running (should be empty):"
pgrep -af "gz sim|move_group|rviz2" || echo "  nothing"
