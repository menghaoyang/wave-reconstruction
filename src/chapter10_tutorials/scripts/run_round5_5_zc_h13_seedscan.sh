#!/usr/bin/env bash
# R5.5: paired phase-seed validation of zero-upcrossing H1/3 at 5/10 Hz.
# 20 cells, each 300 s convergence + 300 s measurement (10 min total).
set -uo pipefail

ROOT=/home/ouc/catkin_ws
TUT="$ROOT/src/chapter10_tutorials"
OUT="$ROOT/wave_eval"
GEN_MASTER_PORT="${GEN_MASTER_PORT:-11399}"
REC_MASTER_PORT="${REC_MASTER_PORT:-11398}"
UDP_CLOUD_PORT="${UDP_CLOUD_PORT:-5020}"
UDP_PARAMS_PORT="${UDP_PARAMS_PORT:-5021}"
GEN_URI="http://localhost:${GEN_MASTER_PORT}"
REC_URI="http://localhost:${REC_MASTER_PORT}"
PREFIX_BASE="${PREFIX:-r55_$(date +%Y%m%d_%H%M%S)}"
SEEDS="${SEEDS:-42 43 44 45 46}"
RATES="${RATES:-5 10}"
CONVERGE="${CONVERGE:-300}"
MEASURE="${MEASURE:-300}"
RUN_SEC=$((CONVERGE + MEASURE))
MANIFEST="$OUT/${PREFIX_BASE}_manifest.csv"

MASTER_PID=""
GEN_PID=""
REC_PID=""
CSV_PIDS=""
CUR_PREFIX=""

kill_tree() {
  local pid="${1:-}" child
  [[ -z "$pid" ]] && return 0
  kill -0 "$pid" 2>/dev/null || return 0
  for child in $(pgrep -P "$pid" 2>/dev/null || true); do
    kill_tree "$child"
  done
  kill -9 "$pid" 2>/dev/null || true
}

pause() {
  sleep "$1" &
  local child=$!
  wait "$child"
}

check_ports_free() {
  local port busy=0
  for port in "$REC_MASTER_PORT" "$GEN_MASTER_PORT"; do
    ss -ltn 2>/dev/null | grep -q ":$port " && { echo "TCP $port busy"; busy=1; }
  done
  for port in "$UDP_CLOUD_PORT" "$UDP_PARAMS_PORT"; do
    ss -lun 2>/dev/null | grep -q ":$port " && { echo "UDP $port busy"; busy=1; }
  done
  [[ "$busy" -eq 0 ]]
}

start_rec_master() {
  ROS_MASTER_URI="$REC_URI" setsid roscore -p "$REC_MASTER_PORT" \
    > "/tmp/${PREFIX_BASE}_roscore.log" 2>&1 &
  MASTER_PID=$!
  local attempt=0
  while [[ "$attempt" -lt 40 ]]; do
    ss -ltn 2>/dev/null | grep -q ":$REC_MASTER_PORT " && return 0
    pause 1
    attempt=$((attempt + 1))
  done
  return 1
}

start_generator() {
  local hs="$1" rate="$2" seed="$3"
  cd "$TUT" || return 1
  ROS_MASTER_URI="$GEN_URI" setsid roslaunch chapter10_tutorials wave_gen_local_r210.launch \
    hs:="$hs" dir_deg:=45.0 pub_rate_hz:="$rate" ochi_phase_seed:="$seed" \
    gen_length_x:=2.0 x_offset:=-1.0 width_y:=2.0 n_points:=4 \
    ochi_lambda1:=1.5 ochi_lambda2:=3.0 ochi_tp_ratio:=2.0 ochi_frac2:=0.35 n_components:=10 \
    udp_ip:=127.0.0.1 udp_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    > "/tmp/${CUR_PREFIX}_gen.log" 2>&1 &
  GEN_PID=$!
}

start_rec_stack() {
  local prefix="$1"
  cd "$TUT" || return 1
  for setting in \
    "min_points 1" "min_points_soft 1" "tide_min_points 1" "sig_probe_min_points 1" \
    "probe_grid_spec_level_mode variance" "probe_grid_spec_window hann" "probe_grid_spec_tapers 1" \
    "lse_spec_enable false" "dir_lse_enable false"; do
    ROS_MASTER_URI="$REC_URI" rosparam set "/livox_wave_processor/${setting% *}" \
      "${setting#* }" 2>/dev/null || true
  done
  ROS_MASTER_URI="$REC_URI" setsid roslaunch chapter10_tutorials wave_udp_eval.launch \
    csv_prefix:="$prefix" udp_cloud_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    x_min:=-3.0 x_max:=3.0 y_min:=-3.0 y_max:=3.0 zc_max_period:=25.0 \
    zc_probe_radii:=1.5 probe_grid_nx:=1 probe_grid_ny:=1 \
    zc_probe_adaptive_enable:=false zc_probe_min_points:=1 \
    rviz_enable:=false foxglove_enable:=false hs_apod_enable:=false zc_h13_cal_enable:=false \
    > "/tmp/${prefix}_launch.log" 2>&1 &
  REC_PID=$!
  pause 90
}

start_recorders() {
  local prefix="$1" spec name topic uri
  CSV_PIDS=""
  for spec in \
    "series:$OUT/${prefix}_series.csv" \
    "grid_stats:/wave/grid_stats" \
    "params_zc:/wave/params_zc" \
    "probe_spec_diag:/wave/probe_spec_diag" \
    "gen_h13:/wave/summary_gen_h13" \
    "gen_components:/wave/params_gen" \
    "summary_gen:/wave/summary_gen"; do
    name="${spec%%:*}"
    topic="${spec#*:}"
    [[ "$name" == "series" ]] && continue
    uri="$REC_URI"
    [[ "$name" == "gen_h13" || "$name" == "gen_components" ]] && uri="$GEN_URI"
    ROS_MASTER_URI="$uri" rostopic echo -p "$topic" \
      > "$OUT/${prefix}_${name}.csv" 2>/dev/null &
    CSV_PIDS="$CSV_PIDS $!"
  done
}

stop_all() {
  local pid
  for pid in $CSV_PIDS; do kill_tree "$pid"; done
  CSV_PIDS=""
  [[ -n "$REC_PID" ]] && kill_tree "$REC_PID"
  REC_PID=""
  [[ -n "$GEN_PID" ]] && kill_tree "$GEN_PID"
  GEN_PID=""
}

cleanup() {
  local status=$?
  echo "[cleanup] stop only this scan process tree (status=$status)"
  stop_all
  [[ -n "$MASTER_PID" ]] && kill_tree "$MASTER_PID"
  MASTER_PID=""
  sleep 2
  echo "[cleanup] isolated ports only; parallel workspace untouched"
}

handle_signal() {
  local code="$1" child
  trap - INT TERM HUP
  for child in $(pgrep -P "$$" 2>/dev/null || true); do
    kill -TERM "$child" 2>/dev/null || true
  done
  exit "$code"
}

wait_for_data() {
  local attempt=0
  while [[ "$attempt" -lt 60 ]]; do
    if [[ -s "$OUT/${CUR_PREFIX}_series.csv" && -s "$OUT/${CUR_PREFIX}_gen_components.csv" ]] \
      && [[ $(wc -l < "$OUT/${CUR_PREFIX}_gen_components.csv") -ge 3 ]]; then
      return 0
    fi
    pause 1
    attempt=$((attempt + 1))
  done
  return 1
}

main() {
  mkdir -p "$OUT"
  set +u
  source /opt/ros/noetic/setup.bash
  source "$ROOT/devel/setup.bash"
  set -u
  if [[ "${DRYRUN:-0}" == "1" ]]; then
    local plan_count=0 seed cell hs rate
    for seed in $SEEDS; do
      for cell in h40 h10; do
        case "$cell" in h40) hs=4.0;; h10) hs=1.0;; esac
        for rate in $RATES; do
          plan_count=$((plan_count + 1))
          echo "DRYRUN ${PREFIX_BASE}_s${seed}_${cell}_f${rate} hs=$hs rate=${rate} seed=$seed"
        done
      done
    done
    echo "DRYRUN total=$plan_count seeds=[$SEEDS] rates=[$RATES] ports=$GEN_MASTER_PORT/$REC_MASTER_PORT+$UDP_CLOUD_PORT/$UDP_PARAMS_PORT"
    return 0
  fi
  check_ports_free || { echo "isolated TCP/UDP port occupied; refusing to start"; return 1; }
  start_rec_master || { echo "recorder master failed to start"; return 1; }
  echo "idx,seed,cell,hs,rate_hz,dir,prefix,converge_sec,measure_sec" > "$MANIFEST"
  local idx=0 seed cell hs rate
  for seed in $SEEDS; do
    for cell in h40 h10; do
      case "$cell" in h40) hs=4.0;; h10) hs=1.0;; esac
      for rate in $RATES; do
        idx=$((idx + 1))
        CUR_PREFIX="${PREFIX_BASE}_s${seed}_${cell}_f${rate}"
        echo "[$idx] $CUR_PREFIX hs=$hs rate=${rate}Hz phase_seed=$seed"
        echo "$idx,$seed,$cell,$hs,$rate,45,$CUR_PREFIX,$CONVERGE,$MEASURE" >> "$MANIFEST"
        start_generator "$hs" "$rate" "$seed"
        pause 8
        if ! kill -0 "$GEN_PID" 2>/dev/null; then
          echo "generator exited for $CUR_PREFIX; skipping cell"
          stop_all
          continue
        fi
        start_rec_stack "$CUR_PREFIX"
        start_recorders "$CUR_PREFIX"
        if ! wait_for_data; then
          echo "timed out waiting for series or generator components: $CUR_PREFIX"
          stop_all
          continue
        fi
        echo "converge ${CONVERGE}s + measure ${MEASURE}s"
        pause "$RUN_SEC"
        stop_all
        echo "[$idx] done series=$(wc -l < "$OUT/${CUR_PREFIX}_series.csv" 2>/dev/null || echo 0)"
        pause 5
      done
    done
  done
  echo "R5.5 all $idx cells scheduled; manifest=$MANIFEST"
}

trap cleanup EXIT
trap 'handle_signal 130' INT
trap 'handle_signal 143' TERM
trap 'handle_signal 129' HUP
main