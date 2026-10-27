#!/usr/bin/env bash
# 第2.3轮连续实验（性能修复后的十工况一次连续调度）
#
# 轮次定位：
#   第2.1/2.2轮分两轮跑以隔离跨段残波污染；本轮在 ZC 帧率修复（0.5→2.9 Hz）
#   与 A 链瘦身后，用「低海况组→高海况组」的升海况顺序做一次连续调度，
#   既验证连续场景，又避免旧轮「高→低」残波污染（小波不会污染大波）。
#
# 配置：
#   生成端 JONSWAP γ=3.3 N=10 等能量离散，Tp=5.1·√Hs
#   波场 50×50 m，均匀采样 3000 点/帧 @10 Hz，背波面 15%，x∈[1,50] m
#   海况 Hs=0.5 m×5 向（5/45/90/135/175）→ Hs=4.0 m×5 向（同向序）
#   每段 600 s + 60 s 过渡，总 10×600 + 9×60 = 6540 s
#   重建端 12×12=144 探针（分位边界、半径 2 m）：零上跨（H1/3/Hm0/Tp/Tm，集合谱融入）
#          + 阵列测向（自适应基线≤0.45λp）+ Welch 集合谱 + 梯度张量浪向（对照）
#
# 说明：实验 launch 内 foxglove_enable:=false（内置 nodelet 版曾在 2.1 轮崩溃导致实验中
#       断），可视化改由外部 standalone bridge 提供，见下方 ensure_bridge。
set -euo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

OUT=/home/ouc/catkin_ws/wave_eval
PREFIX="round23_$(date +%Y%m%d_%H%M%S)"
SCHEDULE="0.5,0.5,0.5,0.5,0.5,4.0,4.0,4.0,4.0,4.0"
DIRS="5,45,90,135,175,5,45,90,135,175"
DUR=600
TRANS=60
N_POINTS=3000
N_SEG=10
TOTAL_SEC=$((N_SEG * DUR + (N_SEG - 1) * TRANS))

echo "=== 第2.3轮连续实验 $PREFIX ==="
echo "10 段（${DUR}s + ${TRANS}s 过渡），总时长 ${TOTAL_SEC}s ≈ $(( TOTAL_SEC / 60 )) 分钟"
echo "顺序：Hs0.5×5向 → Hs4.0×5向（升海况，避免残波污染）"
echo "波场：50×50 m，${N_POINTS} 点/帧 @10 Hz"

# Foxglove 可视化：内置 nodelet bridge 禁用，改由独立 bridge 提供（不干扰实验）
# 关键参数：send_buffer_limit 提到 200MB 并多线程发送——默认 10MB 时高频大点云会
# 挤占发送缓冲，导致低频话题（如 /wave/probe_grid_spectrum）被丢弃，表现为面板无数据。
ensure_bridge() {
  if ! pgrep -f "foxglove_bridge" > /dev/null 2>&1; then
    echo "[foxglove] 启动 standalone bridge (ws://localhost:8765, send_buffer_limit=200MB)"
    nohup rosrun foxglove_bridge foxglove_bridge \
      _send_buffer_limit:=200000000 _num_threads:=4 \
      _min_qos_depth:=1 _max_qos_depth:=10 \
      > /tmp/${PREFIX}_foxglove.log 2>&1 &
    sleep 3
  else
    echo "[foxglove] 已有 bridge 在运行，复用"
  fi
}

cd "$OUT"
roslaunch chapter10_tutorials wave_jonswap_seastate_eval.launch \
  csv_prefix:="$PREFIX" \
  length_x:=50.0 width_y:=50.0 \
  x_min:=1.0 x_max:=50.0 \
  n_points:=$N_POINTS \
  probe_grid_nx:=12 probe_grid_ny:=12 \
  jonswap_equal_energy:=true \
  jonswap_n_components:=10 \
  sea_state_schedule:="$SCHEDULE" \
  sea_state_dir_list:="$DIRS" \
  sea_state_duration:=$DUR transition_duration:=$TRANS \
  jonswap_dir_deg:=5.0 \
  foxglove_enable:=false \
  rviz_enable:=false \
  > /tmp/${PREFIX}_launch.log 2>&1 &
LAUNCH_PID=$!
sleep 30

ensure_bridge

rostopic echo -p /wave/probe_dir         > ${PREFIX}_probe_dir.csv 2>/dev/null &
P1=$!
rostopic echo -p /wave/probe_grid_params > ${PREFIX}_probe_grid.csv 2>/dev/null &
P2=$!
rostopic echo -p /wave/grad_dir          > ${PREFIX}_grad_dir.csv 2>/dev/null &
P3=$!
rostopic echo -p /wave/params_sig        > ${PREFIX}_params_sig.csv 2>/dev/null &
P4=$!
rostopic echo -p /wave/grid_stats        > ${PREFIX}_grid_stats.csv 2>/dev/null &
P5=$!
rostopic echo -p /wave/probe_grid_spectrum > ${PREFIX}_probe_grid_spectrum.csv 2>/dev/null &
P6=$!
rostopic echo -p /wave/reconstruction_timing > ${PREFIX}_timing.csv 2>/dev/null &
P7=$!
echo "记录进程: $P1 $P2 $P3 $P4 $P5 $P6 $P7"
echo "roslaunch PID=$LAUNCH_PID  日志: /tmp/${PREFIX}_launch.log"

# 监控直到调度结束
SCHEDULE_SEC=$((TOTAL_SEC + 120))
echo "预计运行 ${SCHEDULE_SEC}s，监控中..."
sleep "$SCHEDULE_SEC"

kill "$LAUNCH_PID" "$P1" "$P2" "$P3" "$P4" "$P5" "$P6" "$P7" 2>/dev/null || true
sleep 3
pkill -f wave_reconstruction.py 2>/dev/null || true
pkill -f wave_irregular_publisher 2>/dev/null || true
echo "=== 第2.3轮结束，数据在 $OUT/${PREFIX}* ==="
