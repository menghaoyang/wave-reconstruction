#!/usr/bin/env bash
# 在隔离的数值仿真中检验动态姿态补偿（不影响现场 roslaunch / Livox / WIT）。
#
# 隔离手段：独立 rosmaster（默认 :11460），独立 ROS_HOME，独立数据目录。
# 场景：生成端施加已知正弦横摇/纵摇（rot_enable=true），并通过 /livox/imu
#       发布同一姿态；重建端 rotation_deg=0、imu_zero_enable=false，
#       使期望补偿严格等于施加旋转的逆。
set -u

PORT="${PORT:-11460}"
DURATION="${DURATION:-40}"
WS="/home/ouc/catkin_ws"
TUT="$WS/src/chapter10_tutorials"
OUT="$WS/logs/dyncomp_sim"
mkdir -p "$OUT"

# 独立 ROS_HOME，避免与现场 ~/.ros/log 混在一起
export ROS_HOME="$OUT/roshome"
mkdir -p "$ROS_HOME"
export ROS_MASTER_URI="http://127.0.0.1:${PORT}"

source /opt/ros/noetic/setup.bash
source "$WS/devel/setup.bash"

GEN_PID=""
REC_PID=""
CORE_PID=""

cleanup() {
  echo "[dyncomp] 清理..."
  for p in "$REC_PID" "$GEN_PID"; do
    if [[ -n "$p" ]] && kill -0 "$p" 2>/dev/null; then
      kill -INT "$p" 2>/dev/null
      for _ in $(seq 1 20); do kill -0 "$p" 2>/dev/null || break; sleep 0.5; done
      kill -TERM "$p" 2>/dev/null
      pkill -TERM -P "$p" 2>/dev/null
    fi
  done
  if [[ -n "$CORE_PID" ]] && kill -0 "$CORE_PID" 2>/dev/null; then
    kill -INT "$CORE_PID" 2>/dev/null
    for _ in $(seq 1 20); do kill -0 "$CORE_PID" 2>/dev/null || break; sleep 0.5; done
    kill -9 "$CORE_PID" 2>/dev/null
  fi
}
trap cleanup EXIT INT TERM

echo "[dyncomp] 启动独立 roscore :$PORT"
roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
CORE_PID=$!
for _ in $(seq 1 40); do
  rosnode list > /dev/null 2>&1 && break
  sleep 0.5
done

echo "[dyncomp] 启动生成端（施加已知姿态 + 发布 /livox/imu）"
roslaunch chapter10_tutorials wave_irregular_with_rviz.launch \
  rviz_enable:=false \
  rate:=10.0 \
  length_x:=40.0 width_y:=20.0 dx:=0.5 dy:=0.5 \
  n_points:=800 sampling_mode:=uniform random_sampling:=true \
  obs_enable:=false \
  fixed_transform_enable:=false \
  rot_enable:=true rot_signal_mode:=sine \
  rot_sine_amp_deg:="[8.0,6.0,0.0]" rot_sine_freq_hz:="[0.05,0.07,0.0]" \
  rot_zero_enable:=false rot_publish_relative_imu:=false \
  rot_topic:=/livox/imu \
  > "$OUT/gen.log" 2>&1 &
GEN_PID=$!
sleep 6

echo "[dyncomp] 启动重建端（rotation_deg=0, imu_zero_enable=false）"
roslaunch chapter10_tutorials wave_reconstruction.launch \
  rviz_enable:=false foxglove_enable:=false \
  record_enable:=false udp_enable:=false udp_camera_bridge_enable:=false \
  estimators_csv_enable:=false publish_diagnostics:=false publish_error:=false \
  rotation_deg:=0.0 \
  rot_compensate_enable:=true rot_compensate_frame:=sensor \
  rot_topic:=/livox/imu imu_attitude_source:=auto \
  imu_zero_enable:=false \
  x_min:=-25.0 x_max:=25.0 y_min:=-12.0 y_max:=12.0 \
  > "$OUT/rec.log" 2>&1 &
REC_PID=$!
sleep 8

echo "[dyncomp] 采集并核对 ${DURATION}s"
/usr/bin/python3 "$WS/tools/dyncomp_sim_probe.py" --duration "$DURATION"
RC=$?
echo "[dyncomp] 退出码 $RC"
exit $RC
