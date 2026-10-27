#!/usr/bin/env bash
source /opt/ros/noetic/setup.bash >/dev/null 2>&1
export ROS_MASTER_URI=http://localhost:11311
echo "=== rosnode list ==="
rosnode list 2>&1
echo "=== info processor ==="
rosnode info /livox_wave_processor 2>&1 | sed -n '1,60p'
