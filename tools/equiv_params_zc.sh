#!/bin/bash
# 等价性验证：同一 bag 分别以 1× 与 5× 回放，记录 /wave/grid_stats 序列后比对。
# 用法: equiv_params_zc.sh [bag]
set -u

WS=/home/ouc/catkin_ws
PORT=14101
BAG=${1:-/tmp/r57_raw_300s.bag}
DOM="x_min:=-4.5 x_max:=4.5 y_min:=-4.5 y_max:=4.5 zc_probe_radii:=1.5 zc_probe_grid_nx:=3 zc_probe_grid_ny:=3"

export ROS_MASTER_URI="http://localhost:$PORT"
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "$WS/devel/setup.bash"

PAT="wave_reconstruction.launch|roscore -p $PORT|rosmaster --core -p $PORT"

stop_all() {
  local p i
  for p in $(pgrep -f "$PAT"); do kill -INT "$p" 2>/dev/null; done
  for i in $(seq 1 8); do sleep 1; pgrep -f "$PAT" >/dev/null 2>&1 || break; done
  for p in $(pgrep -f "$PAT"); do kill -TERM "$p" 2>/dev/null; done
  sleep 2
  for p in $(pgrep -f "$PAT"); do kill -KILL "$p" 2>/dev/null; done
  sleep 1
}

run_one() {
  local rate=$1 tag=$2 csv="/tmp/eqpz_$2.csv"
  stop_all
  rm -f "$csv"
  # shellcheck disable=SC2086
  setsid nohup roscore -p "$PORT" > "/tmp/eqpz_${tag}_master.log" 2>&1 < /dev/null &
  local i
  for i in $(seq 1 25); do ss -ltn 2>/dev/null | grep -q ":$PORT " && break; sleep 1; done
  ss -ltn 2>/dev/null | grep -q ":$PORT " || { echo "$tag MASTER_FAILED"; return 1; }

  rosparam set /use_sim_time true > /dev/null
  rosparam set /livox_wave_processor/zc_probe_min_points 1 > /dev/null
  # shellcheck disable=SC2086
  setsid nohup roslaunch chapter10_tutorials wave_reconstruction.launch \
    reconstruction_method:=fft fit_only_mode:=false sig_enable:=false zc_enable:=true \
    $DOM \
    rot_sync_enable:=false rot_compensate_enable:=false imu_zero_enable:=false \
    udp_enable:=false udp_camera_bridge_enable:=false foxglove_enable:=false record_enable:=false \
    zc_probe_adaptive_enable:=false zc_probe_min_points:=1 publish_diagnostics:=true \
    > "/tmp/eqpz_${tag}_rec.log" 2>&1 < /dev/null &
  for i in $(seq 1 40); do rosnode list 2>/dev/null | grep -q '/livox_wave_processor' && break; sleep 1; done
  sleep 4

  rostopic echo -p /wave/grid_stats > "$csv" 2> "/tmp/eqpz_${tag}_echo.err" &
  local epid=$!
  echo "--- $tag (rate=${rate}x) play start $(date +%H:%M:%S)"
  rosbag play "$BAG" --clock -r "$rate" --topics /livox/lidar > "/tmp/eqpz_${tag}_play.log" 2>&1
  sleep 2
  kill -INT "$epid" 2>/dev/null || true
  wait "$epid" 2>/dev/null || true
  echo "--- $tag done $(date +%H:%M:%S) rows=$(($(wc -l < "$csv" 2>/dev/null || echo 2) - 2))"
}

run_one 1 1x
run_one 5 5x
stop_all
echo "EQUIV_DONE"
