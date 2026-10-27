#!/usr/bin/env bash
source /opt/ros/noetic/setup.bash >/dev/null 2>&1
export ROS_MASTER_URI=http://localhost:11311
echo "=== norm topology ==="
rostopic info /wave/probe_grid_spec_norm 2>&1 | head -8
echo "=== norm one msg (no arr) ==="
timeout 20 rostopic echo -n1 /wave/probe_grid_spec_norm --noarr 2>&1 | head -14
echo "=== psd hz ==="
timeout 12 rostopic hz /wave/probe_grid_spec_psd 2>&1 | tail -3
