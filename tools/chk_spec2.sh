#!/usr/bin/env bash
source /opt/ros/noetic/setup.bash >/dev/null 2>&1
export ROS_MASTER_URI=http://localhost:11311
echo "=== pubs ==="
rostopic info /wave/probe_grid_spec_psd 2>&1 | head -8
echo "=== echo psd (noarr) ==="
timeout 30 rostopic echo -n1 /wave/probe_grid_spec_psd --noarr 2>&1 | head -8
echo "=== echo norm (noarr) ==="
timeout 30 rostopic echo -n1 /wave/probe_grid_spec_norm --noarr 2>&1 | head -8
