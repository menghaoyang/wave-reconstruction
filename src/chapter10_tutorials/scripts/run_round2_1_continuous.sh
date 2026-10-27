#!/usr/bin/env bash
# 第2.1轮连续实验（2026-10-11 定义，在第2轮基础上两处变化）：
#   ① 调度改为按海况分组：先 Hs=0.5 连续切 5 个浪向，再 Hs=4.0 连续切 5 个浪向
#     （检验小浪→大浪方向的跨段污染，与第2轮交替调度对照）；
#   ② 全域探针网格 7×7=49 → 12×12=144（50m 场 + 2m 半径盒间距≈4.2m，无缝铺满拟合域）。
#   其余同第2轮：JONSWAP N=10 等能量离散、50×50 m、每段 600s+60s 过渡。
set -euo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

OUT=/home/ouc/catkin_ws/wave_eval
PREFIX="round21_$(date +%Y%m%d_%H%M%S)"
SCHEDULE="0.5,0.5,0.5,0.5,0.5,4.0,4.0,4.0,4.0,4.0"
DIRS="5,45,90,135,175,5,45,90,135,175"
DUR=600

echo "=== 第2.1轮连续实验 $PREFIX ==="
echo "调度: 0.5m×5浪向 → 4.0m×5浪向（各 ${DUR}s+60s 过渡），总时长约 $(( (10*DUR + 9*60) / 60 )) 分钟"
echo "探针网格: 12×12=144（铺满 50m 场）"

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
  jonswap_dir_deg:=5.0 jonswap_hs:=0.5 \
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
echo "记录进程: probe_dir=$P1 probe_grid=$P2 grad_dir=$P3 params_sig=$P4 grid_stats=$P5"
echo "roslaunch PID=$LAUNCH_PID  日志: /tmp/${PREFIX}_launch.log"
echo "全部结束后: kill $LAUNCH_PID $P1 $P2 $P3 $P4 $P5"
wait $LAUNCH_PID
kill $P1 $P2 $P3 $P4 $P5 2>/dev/null || true
echo "=== 第2.1轮实验结束，数据在 $OUT/${PREFIX}* ==="
