#!/bin/bash
# 单轮回放倍速测试：起隔离 master(14101) + 重建栈，按给定倍速播压力 bag。
# 用法: replay_rate_test.sh <rate> <tag>
# 输出日志: /tmp/replay_<tag>_launch.log / _play.log / _master.log
set -u

RATE=${1:-1}
TAG=${2:-rate${RATE}}
WS=/home/ouc/catkin_ws
BAG=${BAG:-"$WS/wave_bags/replay_stress_h40_9x9m_81pt_300s.bag"}
# 域/探针参数可被环境变量覆盖（用于复现在线 R5.7 的 4 点/单探针配置）
DOM_ARGS=${DOM_ARGS:-"x_min:=-4.5 x_max:=4.5 y_min:=-4.5 y_max:=4.5 zc_probe_radii:=1.5 zc_probe_grid_nx:=3 zc_probe_grid_ny:=3"}
PORT=14101
LOG="/tmp/replay_${TAG}_launch.log"
PLAY="/tmp/replay_${TAG}_play.log"
MASTERLOG="/tmp/replay_${TAG}_master.log"

cd "$WS" || exit 1
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "$WS/devel/setup.bash"
export ROS_MASTER_URI="http://localhost:$PORT"

PAT="wave_reconstruction.launch|roscore -p $PORT|rosmaster --core -p $PORT|collect_grid_values.py"

stop_all() {
  local p i
  for p in $(pgrep -f "$PAT"); do kill -INT "$p" 2>/dev/null; done
  for i in $(seq 1 10); do
    sleep 1
    pgrep -f "$PAT" >/dev/null 2>&1 || break
  done
  for p in $(pgrep -f "$PAT"); do kill -TERM "$p" 2>/dev/null; done
  sleep 2
  for p in $(pgrep -f "$PAT"); do kill -KILL "$p" 2>/dev/null; done
  sleep 1
}

stop_all
rm -f "$LOG" "$PLAY" "$MASTERLOG"

setsid nohup roscore -p "$PORT" > "$MASTERLOG" 2>&1 < /dev/null &
for i in $(seq 1 25); do
  ss -ltn 2>/dev/null | grep -q ":$PORT " && break
  sleep 1
done
if ! ss -ltn 2>/dev/null | grep -q ":$PORT "; then
  echo "MASTER_FAILED"
  exit 1
fi

rosparam set /use_sim_time true > /dev/null
rosparam set /livox_wave_processor/zc_probe_min_points 1 > /dev/null

setsid nohup roslaunch chapter10_tutorials wave_reconstruction.launch \
  reconstruction_method:=fft fit_only_mode:=false sig_enable:=false zc_enable:=true \
  $DOM_ARGS \
  rot_sync_enable:=false rot_compensate_enable:=false imu_zero_enable:=false \
  udp_enable:=false udp_camera_bridge_enable:=false foxglove_enable:=false record_enable:=false \
  zc_probe_adaptive_enable:=false zc_probe_min_points:=1 > "$LOG" 2>&1 < /dev/null &

for i in $(seq 1 40); do
  rosnode list 2>/dev/null | grep -q '/livox_wave_processor' && break
  sleep 1
done
if ! rosnode list 2>/dev/null | grep -q '/livox_wave_processor'; then
  echo "NODE_FAILED"
  stop_all
  exit 1
fi
sleep 3

echo "=== RATE=${RATE}x START $(date +%H:%M:%S) ==="
VALUES_OUT=${VALUES_OUT:-"/tmp/grid_values_${TAG}.jsonl"}
VALUES_TOPIC=${VALUES_TOPIC:-/wave/grid_stats}

# 先启动回放，让 /clock 存在；再启动采集器（避免切换 /use_sim_time 破坏重建节点）
rosbag play "$BAG" --clock -r "$RATE" --topics /livox/lidar > "$PLAY" 2>&1 &
PLAY_PID=$!
COLL_PID=""
if [ -n "${COLLECT_VALUES:-}" ]; then
  sleep 2
  rm -f "$VALUES_OUT"
  setsid nohup python3 -u "$WS/tools/collect_grid_values.py" "$VALUES_OUT" 1800 "$VALUES_TOPIC" \
    > "/tmp/collect_${TAG}.log" 2>&1 < /dev/null &
  COLL_PID=$(pgrep -f "collect_grid_values.py $VALUES_OUT" | head -1)
fi
wait "$PLAY_PID"
ST=$?
echo "=== RATE=${RATE}x END $(date +%H:%M:%S) status=$ST ==="
if [ -n "$COLL_PID" ]; then
  sleep 2
  kill -INT "$COLL_PID" 2>/dev/null || true
  sleep 2
  kill -TERM "$COLL_PID" 2>/dev/null || true
  echo "values_lines=$(wc -l < "$VALUES_OUT" 2>/dev/null || echo 0)"
fi

# 让尾部积压在 /clock 停止后继续消化（墙钟等待，sim 时间已冻结）
sleep 10

stop_all
echo "launch_log_lines=$(wc -l < "$LOG" 2>/dev/null || echo 0)"
echo "DONE"
