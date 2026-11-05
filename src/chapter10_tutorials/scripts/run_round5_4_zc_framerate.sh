#!/usr/bin/env bash
# =====================================================================
# 第 5.4 轮 B4：上跨零点法帧率扫描（长峰，2 海况 × 4 处理率）
#
# 自变量：生成端实际发布率 1 / 2 / 5 / 10 Hz。
# 海况：h40、h10（双峰 Ochi 长峰，dir=45°，2×2m / 4 点帧）。
# 因变量：H1/3、Tm_zc、4σ、时域 SIG、集合谱 Hm0；另从 grid_stats 时间戳
#         计算真实重建处理率，禁止把发送率当处理率。
# 稳态：每格收敛 300 s + 测量 600 s；总 8 格，约 2.5–3 h。
#
# 自适应探针半径关闭，固定半径 1.5m；dir_lse/lse_spectrum 关闭，避免把
# 重模块负载混入单变量帧率扫描。其余 B 段只保留 SIG/ZC/集合谱。
#
# 并行安全：catkin_ws_sp 使用 master 11411 + UDP 5000/5001/5010/5011；
# 本轮使用 master 11399/11398 + UDP 5020/5021，且清理仅递归 kill 本脚本 PID 树。
#
# 用法：
#   DRYRUN=1 bash run_round5_4_zc_framerate.sh
#   bash run_round5_4_zc_framerate.sh
#   CELLS="h40_f1 h40_f2" bash run_round5_4_zc_framerate.sh
# =====================================================================
set -uo pipefail

ROOT=/home/ouc/catkin_ws
TUT="$ROOT/src/chapter10_tutorials"
OUT="$ROOT/wave_eval"
GEN_MASTER_PORT="${GEN_MASTER_PORT:-11399}"
REC_MASTER_PORT="${REC_MASTER_PORT:-11398}"
UDP_CLOUD_PORT="${UDP_CLOUD_PORT:-5020}"
UDP_PARAMS_PORT="${UDP_PARAMS_PORT:-5021}"
GEN_LAUNCH=wave_gen_local_r210.launch
GEN_URI="http://localhost:${GEN_MASTER_PORT}"
REC_URI="http://localhost:${REC_MASTER_PORT}"

CONVERGE="${CONVERGE:-300}"
MEASURE="${MEASURE:-600}"
TAIL="${TAIL:-40}"
RUN_SEC=$((CONVERGE + MEASURE))
SLOT_SEC=$((RUN_SEC + TAIL + 120))
CELLS="${CELLS:-h40_f1 h40_f2 h40_f5 h40_f10 h10_f1 h10_f2 h10_f5 h10_f10}"
DRYRUN="${DRYRUN:-0}"

PROBE_R=1.5
PROBE_NX=1
PROBE_NY=1
S_SIZE=2
GEN_LX=2
GEN_XOFF=-1.0
N_PTS=4
COND_DIR=45
OCHI_L1=1.5; OCHI_L2=3.0; OCHI_RATIO=2.0; OCHI_FRAC2=0.35; N_COMP=10
PREFIX_BASE="${PREFIX:-r54_$(date +%Y%m%d_%H%M%S)}"
MANIFEST="$OUT/${PREFIX_BASE}_manifest.csv"

CUR_PREFIX=""
GEN_PID=""
REC_PID=""
MASTER_PID=""
CSV_PIDS=""

kill_tree() {
  local pid="${1:-}" kids k
  [ -z "$pid" ] && return 0
  kill -0 "$pid" 2>/dev/null || return 0
  kids=$(pgrep -P "$pid" 2>/dev/null || true)
  for k in $kids; do kill_tree "$k"; done
  kill -9 "$pid" 2>/dev/null || true
}

reap_own_leftovers() {
  local p mp
  for p in $(pgrep -f "[r]osmaster --core -p ${REC_MASTER_PORT}\\b" 2>/dev/null); do kill -9 "$p" 2>/dev/null; done
  for p in $(pgrep -f "[r]osmaster --core -p ${GEN_MASTER_PORT}\\b" 2>/dev/null); do kill -9 "$p" 2>/dev/null; done
  for p in $(pgrep -f "[w]ave_pointcloud_udp_receiver" 2>/dev/null); do
    mp=$(tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -c "ROS_MASTER_URI=http://localhost:${REC_MASTER_PORT}")
    [ "${mp:-0}" = "1" ] && kill -9 "$p" 2>/dev/null
  done
  sleep 2
}

check_ports_free() {
  local p bad=0
  for p in "$REC_MASTER_PORT" "$GEN_MASTER_PORT"; do
    ss -ltn 2>/dev/null | grep -q ":$p " && { echo "TCP $p busy"; bad=1; }
  done
  for p in "$UDP_CLOUD_PORT" "$UDP_PARAMS_PORT"; do
    ss -lun 2>/dev/null | grep -q ":$p " && { echo "UDP $p busy"; bad=1; }
  done
  [ "$bad" = 0 ]
}

cell_hs() { case "$1" in h40_*) echo 4.0;; h10_*) echo 1.0;; *) return 1;; esac; }
cell_rate() { case "$1" in *_f1) echo 1.0;; *_f2) echo 2.0;; *_f5) echo 5.0;; *_f10) echo 10.0;; *) return 1;; esac; }

start_rec_master() {
  ROS_MASTER_URI="$REC_URI" setsid roscore -p "$REC_MASTER_PORT" > "/tmp/${PREFIX_BASE}_roscore.log" 2>&1 &
  MASTER_PID=$!
  local n=0
  while [ "$n" -lt 40 ]; do
    ss -ltn 2>/dev/null | grep -q ":$REC_MASTER_PORT " && return 0
    sleep 1; n=$((n + 1))
  done
  return 1
}

start_generator() {
  local hs="$1" rate="$2"
  cd "$TUT" || return 1
  ROS_MASTER_URI="$GEN_URI" setsid roslaunch chapter10_tutorials "$GEN_LAUNCH" \
    hs:="$hs" dir_deg:="$COND_DIR" pub_rate_hz:="$rate" \
    gen_length_x:="$GEN_LX" x_offset:="$GEN_XOFF" width_y:="$S_SIZE" n_points:="$N_PTS" \
    ochi_lambda1:="$OCHI_L1" ochi_lambda2:="$OCHI_L2" \
    ochi_tp_ratio:="$OCHI_RATIO" ochi_frac2:="$OCHI_FRAC2" n_components:="$N_COMP" \
    udp_ip:=127.0.0.1 udp_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    > "/tmp/${CUR_PREFIX}_gen.log" 2>&1 &
  GEN_PID=$!
}

start_rec_stack() {
  local prefix="$1"
  cd "$TUT" || return 1
  for kv in \
    "min_points 1" "min_points_soft 1" "tide_min_points 1" "sig_probe_min_points 1" \
    "probe_grid_spec_level_mode variance" "probe_grid_spec_window hann" "probe_grid_spec_tapers 1" \
    "lse_spec_enable false" "dir_lse_enable false"; do
    ROS_MASTER_URI="$REC_URI" rosparam set "/livox_wave_processor/${kv% *}" "${kv#* }" 2>/dev/null || true
  done
  ROS_MASTER_URI="$REC_URI" setsid roslaunch chapter10_tutorials wave_udp_eval.launch \
    csv_prefix:="$prefix" udp_cloud_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    x_min:=-3.0 x_max:=3.0 y_min:=-3.0 y_max:=3.0 \
    zc_max_period:=25.0 \
    zc_probe_radii:="$PROBE_R" probe_grid_nx:="$PROBE_NX" probe_grid_ny:="$PROBE_NY" \
    zc_probe_adaptive_enable:=false zc_probe_min_points:=1 \
    rviz_enable:=false foxglove_enable:=false hs_apod_enable:=false zc_h13_cal_enable:=false \
    > "/tmp/${prefix}_launch.log" 2>&1 &
  REC_PID=$!
  sleep 90
}

start_csv_recorders() {
  local prefix="$1" spec name topic
  CSV_PIDS=""
  for spec in \
    "probe_grid:/wave/probe_grid_params" "probe_spec_diag:/wave/probe_spec_diag" \
    "params_hs_ts:/wave/params_hs_ts" "params_zc:/wave/params_zc" \
    "params_tdSIG:/wave/params_hs_tdsig" "grid_stats:/wave/grid_stats" \
    "timing:/wave/reconstruction_timing" "params_gen:/wave/summary_gen"; do
    name="${spec%%:*}"; topic="${spec#*:}"
    ROS_MASTER_URI="$REC_URI" rostopic echo -p "$topic" > "$OUT/${prefix}_${name}.csv" 2>/dev/null &
    CSV_PIDS="$CSV_PIDS $!"
  done
}

stop_all() {
  local p
  for p in $CSV_PIDS; do kill_tree "$p"; done
  CSV_PIDS=""
  [ -n "$REC_PID" ] && kill_tree "$REC_PID"; REC_PID=""
  [ -n "$GEN_PID" ] && kill_tree "$GEN_PID"; GEN_PID=""
}

cleanup() {
  local rc=$?
  echo "[cleanup] stop own process trees (rc=$rc)"
  stop_all
  [ -n "$MASTER_PID" ] && kill_tree "$MASTER_PID"; MASTER_PID=""
  sleep 2
  echo "[cleanup] isolated ports only; sp untouched"
}

handle_signal() {
  local code="$1" child
  trap - INT TERM HUP
  # Bash defers traps while waiting on foreground sleep/roslaunch helpers.
  # Terminate only direct children of this script, then let EXIT cleanup kill
  # their remaining process trees and exit instead of resuming the cell loop.
  for child in $(pgrep -P "$$" 2>/dev/null || true); do
    kill -TERM "$child" 2>/dev/null || true
  done
  exit "$code"
}

wait_for_cloud() {
  local n=0
  while [ "$n" -lt 240 ]; do
    if [ -f "$OUT/${CUR_PREFIX}_series.csv" ] && grep -qE ',(0\.5|1\.0|2\.0|3\.0|4\.0),' "$OUT/${CUR_PREFIX}_series.csv" 2>/dev/null; then
      return 0
    fi
    sleep 3; n=$((n + 3))
  done
  return 1
}

main() {
  mkdir -p "$OUT"
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
  # shellcheck disable=SC1091
  source "$ROOT/devel/setup.bash"
  set -u
  if [ "$DRYRUN" = "1" ]; then
    echo "DRYRUN prefix=$PREFIX_BASE master=$GEN_MASTER_PORT/$REC_MASTER_PORT udp=$UDP_CLOUD_PORT/$UDP_PARAMS_PORT"
    for c in $CELLS; do echo "$c Hs=$(cell_hs "$c") rate=$(cell_rate "$c") adaptive=false"; done
    return 0
  fi
  check_ports_free || { echo "✗ isolated port occupied"; return 1; }
  reap_own_leftovers
  check_ports_free || { echo "✗ isolated port occupied after reap"; return 1; }
  start_rec_master || { echo "✗ recorder master failed"; return 1; }
  echo "idx,cell,hs,rate_hz,dir,prefix,converge_sec,measure_sec" > "$MANIFEST"
  local idx=0 cell hs rate
  for cell in $CELLS; do
    idx=$((idx + 1)); hs=$(cell_hs "$cell") || return 2; rate=$(cell_rate "$cell") || return 2
    CUR_PREFIX="${PREFIX_BASE}_${cell}"
    echo "[$idx/8] $CUR_PREFIX hs=$hs rate=${rate}Hz (publisher target)"
    echo "$idx,$cell,$hs,$rate,$COND_DIR,$CUR_PREFIX,$CONVERGE,$MEASURE" >> "$MANIFEST"
    start_generator "$hs" "$rate"; sleep 8
    if ! kill -0 "$GEN_PID" 2>/dev/null; then echo "✗ generator died"; tail -10 "/tmp/${CUR_PREFIX}_gen.log"; stop_all; continue; fi
    start_rec_stack "$CUR_PREFIX"
    start_csv_recorders "$CUR_PREFIX"
    wait_for_cloud 240 || echo "⚠ no valid summary_gen within 240s"
    echo "converge ${CONVERGE}s + measure ${MEASURE}s"
    sleep "$((CONVERGE + MEASURE))"
    stop_all
    echo "[$idx] done series=$(wc -l < "$OUT/${CUR_PREFIX}_series.csv" 2>/dev/null || echo 0)"
    sleep 5
  done
  echo "B4 all ${idx} cells complete: $OUT/${PREFIX_BASE}_*"
}

trap cleanup EXIT
trap 'handle_signal 130' INT
trap 'handle_signal 143' TERM
trap 'handle_signal 129' HUP
main
