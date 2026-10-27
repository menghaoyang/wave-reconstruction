#!/usr/bin/env bash
# 第2轮连续实验（2026-10-11 定义，在第1轮基础上每工况 20min→10min）：
#   生成端 JONSWAP γ=3.3、N=10 等能量离散；波场 50×50 m；
#   浪向 5/45/90/135/175，每向 Hs=4.0→0.5 交替共 10 段，每段 10 min + 60 s 过渡；
#   背波面保留 15%；重建端旋转补偿关闭。
#   可视化：RViz 点云 + Foxglove(ws://localhost:8765 经 VS Code 端口转发，
#   仪表盘 foxglove/round2_dashboard.json，含潮位曲线)。
#   落盘：wave_eval/<prefix>_*.csv + round2_*.csv（测向/集合谱/梯度）。
set -euo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

OUT=/home/ouc/catkin_ws/wave_eval
PREFIX="round2_$(date +%Y%m%d_%H%M%S)"
SCHEDULE="4.0,0.5,4.0,0.5,4.0,0.5,4.0,0.5,4.0,0.5"
DIRS="5,45,90,135,175,5,45,90,135,175"
DUR=600

echo "=== 第2轮连续实验 $PREFIX ==="
echo "10 段（每段 ${DUR}s + 60s 过渡），总时长约 $(( (10*DUR + 9*60) / 60 )) 分钟"
echo "Foxglove: ws://localhost:8765（VS Code 端口转发 8765）  仪表盘 foxglove/round2_dashboard.json"

cd "$OUT"
roslaunch chapter10_tutorials wave_jonswap_seastate_eval.launch \
  csv_prefix:="$PREFIX" \
  length_x:=50.0 width_y:=50.0 \
  x_min:=1.0 x_max:=50.0 \
  jonswap_equal_energy:=true \
  jonswap_n_components:=10 \
  sea_state_schedule:="$SCHEDULE" \
  sea_state_dir_list:="$DIRS" \
  sea_state_duration:=$DUR transition_duration:=60.0 \
  jonswap_dir_deg:=5.0 jonswap_hs:=4.0 \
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
echo "记录进程: probe_dir=$P1 probe_grid=$P2 grad_dir=$P3 params_sig=$P4"
echo "roslaunch PID=$LAUNCH_PID  日志: /tmp/${PREFIX}_launch.log"
echo "全部结束后: kill $LAUNCH_PID $P1 $P2 $P3 $P4"
wait $LAUNCH_PID
kill $P1 $P2 $P3 $P4 2>/dev/null || true
echo "=== 第2轮实验结束，数据在 $OUT/${PREFIX}* ==="
