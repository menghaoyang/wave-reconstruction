#!/usr/bin/env bash
# 第2.2轮（补跑第2.1轮缺失的高海况段）：
#   Hs=4.0 × 5 个浪向（5/45/90/135/175），每段 600s + 60s 过渡
#   关键修复：foxglove_enable:=false（第2.1轮因 foxglove_nodelet_manager 崩溃导致实验中断）
set -euo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

OUT=/home/ouc/catkin_ws/wave_eval
PREFIX="round22_$(date +%Y%m%d_%H%M%S)"
SCHEDULE="4.0,4.0,4.0,4.0,4.0"
DIRS="5,45,90,135,175"
DUR=600

echo "=== 第2.2轮（补跑高海况段） $PREFIX ==="
echo "5 段（各 ${DUR}s+60s 过渡），总时长约 $(( (5*DUR + 4*60) / 60 )) 分钟"
echo "foxglove 已禁用（防 nodelet 崩溃中断实验）"

cd "$OUT"
roslaunch chapter10_tutorials wave_jonswap_seastate_eval.launch \
  csv_prefix:="$PREFIX" \
  length_x:=50.0 width_y:=50.0 \
  x_min:=1.0 x_max:=50.0 \
  probe_grid_nx:=12 probe_grid_ny:=12 \
  jonswap_equal_energy:=true \
  jonswap_n_components:=10 \
  sea_state_schedule:="$SCHEDULE" \
  sea_state_dir_list:="$DIRS" \
  sea_state_duration:=$DUR transition_duration:=60.0 \
  jonswap_dir_deg:=5.0 jonswap_hs:=4.0 \
  foxglove_enable:=false \
  rviz_enable:=false \
  > /tmp/${PREFIX}_launch.log 2>&1 &
LAUNCH_PID=$!
sleep 30

rostopic echo -p /wave/probe_dir        > ${PREFIX}_probe_dir.csv 2>/dev/null &
P1=$!
rostopic echo -p /wave/probe_grid_params > ${PREFIX}_probe_grid.csv 2>/dev/null &
P2=$!
rostopic echo -p /wave/grad_dir          > ${PREFIX}_grad_dir.csv 2>/dev/null &
P3=$!
rostopic echo -p /wave/params_sig        > ${PREFIX}_params_sig.csv 2>/dev/null &
P4=$!
rostopic echo -p /wave/grid_stats        > ${PREFIX}_grid_stats.csv 2>/dev/null &
P5=$!
echo "记录进程: $P1 $P2 $P3 $P4 $P5"
echo "roslaunch PID=$LAUNCH_PID  日志: /tmp/${PREFIX}_launch.log"

# 持续监控直到调度结束
SCHEDULE_SEC=$((5 * DUR + 4 * 60 + 120))
echo "预计运行 ${SCHEDULE_SEC}s，监控中..."
sleep "$SCHEDULE_SEC"

# 正常停止
kill "$LAUNCH_PID" "$P1" "$P2" "$P3" "$P4" "$P5" 2>/dev/null || true
sleep 3
pkill -f wave_reconstruction.py 2>/dev/null || true
pkill -f wave_irregular_publisher 2>/dev/null || true
echo "=== 第2.2轮结束，数据在 $OUT/${PREFIX}* ==="
