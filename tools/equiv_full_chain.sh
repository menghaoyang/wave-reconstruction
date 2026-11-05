#!/bin/bash
# R5.7 完整链路等价性验证：双 master + UDP + 评估栈，单格 h40/f5/BASE3/seed42。
# 用法: equiv_full_chain.sh <speed> <tag> [wall_extra]
#   speed=1 时按真实时间跑；speed=5 时用共同 T0 的快进时钟跑（仿真时长不变）。
set -u

SPEED=${1:-5}
TAG=${2:-eq$1}
WS=/home/ouc/catkin_ws
TUT="$WS/src/chapter10_tutorials"
OUT="$WS/wave_eval"
GEN_MASTER_PORT=11399
REC_MASTER_PORT=11398
GEN_URI="http://localhost:$GEN_MASTER_PORT"
REC_URI="http://localhost:$REC_MASTER_PORT"
UDP_CLOUD_PORT=5020
UDP_PARAMS_PORT=5021
HS=4.0
RATE=5
SEED=42
PREFIX="eqv${SPEED}x_h40_f5_BASE3_s42"
SIM_TOTAL=1000   # 时钟总仿真时长（足够覆盖 180 收敛 + 300 测量 + 余量）

export ROS_MASTER_URI="$REC_URI"
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "$WS/devel/setup.bash"
mkdir -p "$OUT"

PAT="wave_gen_local_r210.launch|wave_udp_eval.launch|fast_clock.py|roscore -p $GEN_MASTER_PORT|roscore -p $REC_MASTER_PORT|rosmaster --core -p $GEN_MASTER_PORT|rosmaster --core -p $REC_MASTER_PORT|$PREFIX"

stop_all() {
  local p i
  for p in $(pgrep -f "$PAT"); do kill -INT "$p" 2>/dev/null; done
  for i in $(seq 1 10); do sleep 1; pgrep -f "$PAT" >/dev/null 2>&1 || break; done
  for p in $(pgrep -f "$PAT"); do kill -TERM "$p" 2>/dev/null; done
  sleep 2
  for p in $(pgrep -f "$PAT"); do kill -KILL "$p" 2>/dev/null; done
  sleep 1
}

wait_sim() {  # 按仿真秒等待
  local sims=$1
  awk "BEGIN{exit !($sims>=0)}" || return 1
  sleep "$(awk "BEGIN{printf \"%.2f\", $sims/$SPEED}")"
}

stop_all
rm -f "$OUT/${PREFIX}_series.csv"

# 1) 两个 master
ROS_MASTER_URI="$GEN_URI" setsid nohup roscore -p "$GEN_MASTER_PORT" > "/tmp/${PREFIX}_gen_master.log" 2>&1 < /dev/null &
ROS_MASTER_URI="$REC_URI" setsid nohup roscore -p "$REC_MASTER_PORT" > "/tmp/${PREFIX}_rec_master.log" 2>&1 < /dev/null &
for i in $(seq 1 30); do
  ss -ltn 2>/dev/null | grep -q ":$GEN_MASTER_PORT " && ss -ltn 2>/dev/null | grep -q ":$REC_MASTER_PORT " && break
  sleep 1
done
ss -ltn 2>/dev/null | grep -q ":$GEN_MASTER_PORT " || { echo "GEN_MASTER_FAILED"; exit 1; }
ss -ltn 2>/dev/null | grep -q ":$REC_MASTER_PORT " || { echo "REC_MASTER_FAILED"; exit 1; }

# 2) 共同 T0 的快进时钟（先于 use_sim_time 启动）
T0=$(awk "BEGIN{printf \"%.3f\", systime()+6}")
ROS_MASTER_URI="$GEN_URI" setsid nohup python3 -u "$WS/tools/fast_clock.py" "$SPEED" "$SIM_TOTAL" 50 "$T0" \
  > "/tmp/${PREFIX}_clock_gen.log" 2>&1 < /dev/null &
ROS_MASTER_URI="$REC_URI" setsid nohup python3 -u "$WS/tools/fast_clock.py" "$SPEED" "$SIM_TOTAL" 50 "$T0" \
  > "/tmp/${PREFIX}_clock_rec.log" 2>&1 < /dev/null &
sleep 2
ROS_MASTER_URI="$GEN_URI" rosparam set /use_sim_time true > /dev/null
ROS_MASTER_URI="$REC_URI" rosparam set /use_sim_time true > /dev/null
echo "[$TAG] speed=${SPEED}x t0=$T0"

# 3) 生成端
cd "$TUT" || exit 1
ROS_MASTER_URI="$GEN_URI" setsid nohup roslaunch chapter10_tutorials wave_gen_local_r210.launch \
  hs:="$HS" dir_deg:=45.0 pub_rate_hz:="$RATE" ochi_phase_seed:="$SEED" phase_lock_to_start:=true \
  dir_spread_deg:=32.5 dir_n_sub:=3 \
  gen_length_x:=2.0 x_offset:=-1.0 width_y:=2.0 n_points:=4 \
  ochi_lambda1:=1.5 ochi_lambda2:=3.0 ochi_tp_ratio:=2.0 ochi_frac2:=0.35 n_components:=10 \
  udp_ip:=127.0.0.1 udp_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
  > "/tmp/${PREFIX}_gen.log" 2>&1 < /dev/null &
wait_sim 90

# 4) 评估栈（含 UDP 接收与 CSV logger）
for setting in \
  "min_points 1" "min_points_soft 1" "tide_min_points 1" "sig_probe_min_points 1" \
  "probe_grid_spec_level_mode variance" "probe_grid_spec_window hann" "probe_grid_spec_tapers 1" \
  "lse_spec_enable false" "dir_lse_enable false"; do
  ROS_MASTER_URI="$REC_URI" rosparam set "/livox_wave_processor/${setting% *}" "${setting#* }" 2>/dev/null || true
done
cd "$WS" || exit 1
ROS_MASTER_URI="$REC_URI" setsid nohup roslaunch chapter10_tutorials wave_udp_eval.launch \
  csv_prefix:="$PREFIX" udp_cloud_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
  x_min:=-3.0 x_max:=3.0 y_min:=-3.0 y_max:=3.0 zc_max_period:=25.0 \
  zc_probe_centers:=0.0,0.0 zc_probe_radii:=1.5 probe_grid_nx:=1 probe_grid_ny:=1 \
  zc_probe_adaptive_enable:=false zc_probe_min_points:=1 \
  zc_smooth_window:=3 zc_smooth_window_sec:=0.0 zc_extrema_interp_enable:=false \
  rviz_enable:=false foxglove_enable:=false hs_apod_enable:=false zc_h13_cal_enable:=false \
  > "/tmp/${PREFIX}_launch.log" 2>&1 < /dev/null &

echo "[$TAG] rec stack started, waiting 300s sim for convergence + 300s sim measurement"
wait_sim 600
echo "[$TAG] series rows=$(($(wc -l < "$OUT/${PREFIX}_series.csv" 2>/dev/null || echo 2) - 2))"

stop_all
echo "EQUIV_CHAIN_DONE prefix=$PREFIX"
