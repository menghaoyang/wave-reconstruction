#!/usr/bin/env bash
# 一键回放某个工况 bag 到 Foxglove（自动拉起 roscore / bridge / 谱拆分节点）。
#
# 用法：
#   bash replay_segment.sh <bag路径|编号> [--loop]
#   例：bash replay_segment.sh 2            # 回放 seg02
#       bash replay_segment.sh wave_bags/round23_20261012_212759_seg06_Hs4.0m_dir5deg.bag
#       bash replay_segment.sh 6 --loop     # 循环回放 seg06
#
# 说明：
#   - bridge 带 send_buffer_limit=200MB（默认 10MB 会导致低频话题被丢弃，波浪谱面板会空）
#   - spectrum_splitter 把 /wave/probe_grid_spectrum 拆成 /wave/probe_grid_spec_psd，
#     供"波浪谱"面板（X=数组索引）绘制；旧 bag 未录 PSD 时靠它补齐
set -uo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

WS=/home/ouc/catkin_ws
BAG_DIR=$WS/wave_bags
ARG="${1:?用法: $0 <bag路径|段号> [--loop]}"
LOOP_FLAG=""
[ "${2:-}" = "--loop" ] && LOOP_FLAG="-l"

# 参数是数字则拼成该轮的 bag 路径
if [[ "$ARG" =~ ^[0-9]+$ ]]; then
  n=$(printf "%02d" "$ARG")
  BAG=$(ls -1 "$BAG_DIR"/*_seg${n}_*.bag 2>/dev/null | head -1)
else
  BAG="$ARG"
fi
[ -f "$BAG" ] || { echo "找不到 bag: $BAG"; exit 1; }
echo "回放: $BAG"

# 1) roscore
if ! pgrep -f "rosmaster" > /dev/null 2>&1; then
  echo "[roscore] 启动"
  nohup roscore > /tmp/replay_roscore.log 2>&1 &
  sleep 6
else
  echo "[roscore] 复用"
fi

# 2) foxglove bridge（关键：大缓冲 + 多线程）
if ! pgrep -f "foxglove_bridge" > /dev/null 2>&1; then
  echo "[bridge] 启动 (ws://localhost:8765, send_buffer_limit=200MB)"
  nohup rosrun foxglove_bridge foxglove_bridge \
    _send_buffer_limit:=200000000 _num_threads:=4 \
    _min_qos_depth:=1 _max_qos_depth:=10 \
    > /tmp/replay_bridge.log 2>&1 &
  sleep 4
else
  echo "[bridge] 复用"
fi

# 3) 谱拆分节点
if ! pgrep -f "spectrum_splitter.py" > /dev/null 2>&1; then
  echo "[splitter] 启动（谱 → spec_psd）"
  nohup python3 "$WS/src/chapter10_tutorials/scripts/spectrum_splitter.py" > /tmp/replay_splitter.log 2>&1 &
  sleep 3
else
  echo "[splitter] 复用"
fi

# 4) 回放
if pgrep -f "rosbag play" > /dev/null 2>&1; then
  echo "[rosbag] 停掉上一个回放"
  pkill -f "rosbag play"; sleep 2
fi
echo "[rosbag] 开始回放 ${LOOP_FLAG:-（单次）}"
nohup rosbag play $LOOP_FLAG --clock "$BAG" > /tmp/replay_bag.log 2>&1 &
sleep 5
echo "---"
echo "Foxglove 连接: ws://localhost:8765 （若面板显示'没有数据源'，用 菜单→打开连接… 手动连一次）"
echo "话题数: $(rostopic list 2>/dev/null | grep -cE '/wave|livox')"
