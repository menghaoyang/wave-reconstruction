#!/bin/bash
# 单次运动健康检查：起一条 C 态链路（有姿态 + 开补偿），采样倾角对比。
# 用法: check_motion_health.sh [hs] [amp] [秒数]
set -u
HS=${1:-0.5}
AMP=${2:-"[4.0,4.0,0.0]"}
SECS=${3:-20}
WS=/home/ouc/catkin_ws
PORT=11396
export ROS_MASTER_URI="http://localhost:$PORT"
source /opt/ros/noetic/setup.bash
source "$WS/devel/setup.bash"

PAT="wave_irregular_publisher.py|wave_motion_eval.launch|roscore -p $PORT|rosmaster --core -p $PORT|wave_reconstruction|livox_wave_processor"

cleanup() {
  local p i
  for p in $(pgrep -f "$PAT"); do kill -INT "$p" 2>/dev/null; done
  for i in $(seq 1 6); do sleep 1; pgrep -f "$PAT" >/dev/null 2>&1 || break; done
  for p in $(pgrep -f "$PAT"); do kill -9 "$p" 2>/dev/null; done
}
trap cleanup EXIT

cd "$WS" || exit 1
cleanup; sleep 2
roscore -p "$PORT" > /tmp/hm_master.log 2>&1 &
for i in $(seq 1 30); do ss -ltn 2>/dev/null | grep -q ":$PORT " && break; sleep 1; done

/usr/bin/python3 tools/make_motion_components.py --hs "$HS" --node wave_motion_pub \
  --out /tmp/hm_comps.yaml > /dev/null || exit 1
rosparam load /tmp/hm_comps.yaml
for kv in "rate 5.0" "length_x 6.0" "width_y 6.0" "x_offset -3.0" "n_points 36" "random_sampling true" \
          "sampling_mode uniform" "resample_each_frame true" "sample_seed 50" \
          "fixed_transform_enable false" "backface_enable false" "noise_enable false" \
          "rot_enable true" "rot_apply_sense sensor" "rot_signal_mode sine" \
          "rot_each_frame true" "rot_seed 7" "rot_max_deg [3.0,3.0,0.0]" \
          "rot_from_wave_enable false"; do
  rosparam set "/wave_motion_pub/${kv% *}" "${kv#* }"
done
rosparam set /wave_motion_pub/rot_sine_amp_deg "$AMP"
rosparam set /wave_motion_pub/rot_sine_freq_hz "[0.05,0.07,0.0]"
rosparam set /wave_motion_pub/rot_topic /wave/rot_angles

rosrun chapter10_tutorials wave_irregular_publisher.py __name:=wave_motion_pub \
  > /tmp/hm_gen.log 2>&1 &
sleep 4
roslaunch chapter10_tutorials wave_motion_eval.launch csv_prefix:=hm_health \
  rot_compensate_enable:=true rot_topic:=/wave/rot_angles \
  rot_msg_type:=imu imu_attitude_source:=orientation \
  rot_sync_enable:=false imu_zero_enable:=false \
  > /tmp/hm_eval.log 2>&1 &
sleep 12
/usr/bin/python3 tools/check_motion_health.py "$SECS" 2>&1 | grep -v "^\[INFO\]"
