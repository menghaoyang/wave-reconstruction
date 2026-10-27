#!/usr/bin/env bash
source /opt/ros/noetic/setup.bash >/dev/null 2>&1
export ROS_MASTER_URI=http://localhost:11311
echo "=== nodes ==="
rosnode list 2>&1 | head -20
echo "=== topics (wave) ==="
rostopic list 2>&1 | grep -i 'wave' | sort | head -60
