#!/usr/bin/env bash
# Above-surface noise screening runner. DRYRUN is side-effect free.
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$SCRIPT_DIR/../../.." && pwd)"
TUT="$WS/src/chapter10_tutorials"
OUT="$WS/wave_eval"
PLAN="${1:-$SCRIPT_DIR/plans/above_surface_noise_screen.csv}"
DRYRUN="${DRYRUN:-0}"
RUN_PREFIX="${RUN_PREFIX:-above_noise_$(date +%Y%m%d_%H%M%S)}"
CONVERGE_OVERRIDE="${CONVERGE_SEC:-}"
MEASURE_OVERRIDE="${MEASURE_SEC:-}"
GEN_MASTER_PORT="${GEN_MASTER_PORT:-11399}"
EVAL_MASTER_PORT="${EVAL_MASTER_PORT:-11499}"
UDP_CLOUD_PORT="${UDP_CLOUD_PORT:-5020}"
UDP_PARAMS_PORT="${UDP_PARAMS_PORT:-5021}"
PROBE_R="${PROBE_R:-1.0}"
SHADOW_THRESHOLD_SIGMA="${SHADOW_THRESHOLD_SIGMA:-3.0}"
SHADOW_MAX_MODEL_AGE_SEC="${SHADOW_MAX_MODEL_AGE_SEC:-20.0}"
SHADOW_MIN_WAVE_SUPPORT="${SHADOW_MIN_WAVE_SUPPORT:-2}"
GEN_PID=""
EVAL_PID=""
CELL_GEN_PID=""
CELL_EVAL_PID=""
RECORDER_PIDS=""
LOCK="$OUT/.above_surface_noise.lock"
MANIFEST="$OUT/${RUN_PREFIX}_manifest.csv"

if [[ ! -r "$PLAN" ]]; then
  echo "plan not readable: $PLAN" >&2
  exit 2
fi

filter_args() {
  case "$1" in
    F0) echo "prefilter_enable:=false prefilter_mad_enable:=false ror_enable:=false temporal_enable:=false sor_enable:=false mcf_enable:=false" ;;
    F1) echo "prefilter_enable:=true prefilter_mad_enable:=true ror_enable:=true temporal_enable:=true sor_enable:=true mcf_enable:=true" ;;
    F2) echo "prefilter_enable:=false prefilter_mad_enable:=false ror_enable:=false temporal_enable:=true sor_enable:=false mcf_enable:=false" ;;
    F3) echo "prefilter_enable:=false prefilter_mad_enable:=false ror_enable:=true temporal_enable:=false sor_enable:=true mcf_enable:=false" ;;
    *) echo "invalid filter tag: $1" >&2; return 2 ;;
  esac
}

cell_args() {
  local cell="$1" enabled="$2" wave_seed="$3" noise_seed="$4" hs="$5" dir="$6"
  local k="$7" layout="$8" offset="$9" ftag="${10}" prefix
  local noise_args eval_noise_args
  prefix="${RUN_PREFIX}_${cell}"
  if [[ "$k" -gt 0 ]]; then
    noise_args="noise_enable:=true noise_mode:=above_surface noise_layout:=$layout noise_per_frame:=$k noise_offset_min_hs:=$offset noise_offset_max_hs:=$offset noise_seed:=$noise_seed"
    eval_noise_args="noise_truth_count:=$k"
  else
    noise_args="noise_enable:=false noise_seed:=$noise_seed"
    eval_noise_args="noise_truth_count:=0"
  fi
  echo "DRYRUN $prefix enabled=$enabled wave_seed=$wave_seed noise_seed=$noise_seed Hs=$hs dir=$dir K=$k layout=$layout offset_hs=$offset filter=$ftag"
  echo "  gen: hs:=$hs dir_deg:=$dir ochi_phase_seed:=$wave_seed gen_length_x:=6 x_offset:=-3 width_y:=6 n_points:=36 udp_ip:=127.0.0.1 udp_port:=$UDP_CLOUD_PORT udp_params_port:=$UDP_PARAMS_PORT $noise_args"
  echo "  eval: csv_prefix:=$prefix udp_cloud_port:=$UDP_CLOUD_PORT udp_params_port:=$UDP_PARAMS_PORT noise_truth_tracking_enable:=true $eval_noise_args noise_shadow_enable:=true noise_shadow_residual_threshold_sigma:=$SHADOW_THRESHOLD_SIGMA noise_shadow_max_model_age_sec:=$SHADOW_MAX_MODEL_AGE_SEC noise_shadow_min_wave_support:=$SHADOW_MIN_WAVE_SUPPORT zc_probe_radii:=$PROBE_R $(filter_args "$ftag")"
}

# DRYRUN prints only active rows and exits before ROS sourcing, mkdir, locks, or output files.
if [[ "$DRYRUN" == "1" ]]; then
  while IFS=, read -r cell enabled wave_seed noise_seed hs dir k layout offset ftag converge measure _; do
    case "$cell" in ""|cell|\#*) continue ;; esac
    [[ "$enabled" == "1" ]] || continue
    cell_args "$cell" "$enabled" "$wave_seed" "$noise_seed" "$hs" "$dir" "$k" "$layout" "$offset" "$ftag"
  done < "$PLAN"
  exit 0
fi

source /opt/ros/noetic/setup.bash
source "$WS/devel/setup.bash"
mkdir -p "$OUT"
if [[ -e "$LOCK" ]]; then
  old_pid=$(<"$LOCK")
  if [[ -n "$old_pid" ]] && kill -0 "$old_pid" 2>/dev/null; then
    echo "another above-surface runner is active (pid=$old_pid)" >&2
    exit 3
  fi
fi
printf '%s\n' "$$" > "$LOCK"

stop_group() {
  local pid="$1"
  [[ -n "$pid" ]] || return 0
  kill -INT -- "-$pid" 2>/dev/null || true
  for _ in {1..5}; do
    kill -0 "$pid" 2>/dev/null || return 0
    sleep 1
  done
  kill -TERM -- "-$pid" 2>/dev/null || true
  sleep 1
  kill -KILL -- "-$pid" 2>/dev/null || true
}

cleanup() {
  local pid
  for pid in $RECORDER_PIDS; do kill -INT "$pid" 2>/dev/null || true; done
  RECORDER_PIDS=""
  stop_group "$GEN_PID"
  stop_group "$EVAL_PID"
  stop_group "$CELL_GEN_PID"
  stop_group "$CELL_EVAL_PID"
  rm -f "$LOCK"
}
trap cleanup EXIT INT TERM HUP

port_free() {
  local port="$1" proto="$2"
  if ss -"$proto" -lpn 2>/dev/null | grep -q ":${port}[[:space:]]"; then
    echo "[ABORT] $proto port $port is already in use; no process will be stopped" >&2
    return 1
  fi
}

for port in "$GEN_MASTER_PORT" "$EVAL_MASTER_PORT"; do port_free "$port" t || exit 4; done
for port in "$UDP_CLOUD_PORT" "$UDP_PARAMS_PORT"; do port_free "$port" u || exit 4; done
if [[ "$GEN_MASTER_PORT" == "$EVAL_MASTER_PORT" ]]; then
  echo "generator and evaluator master ports must differ" >&2
  exit 4
fi

start_master() {
  local port="$1" uri="$2" log="$3"
  ROS_MASTER_URI="$uri" setsid roscore -p "$port" > "$log" 2>&1 < /dev/null &
  echo $!
}

wait_port() {
  local port="$1"
  for _ in {1..30}; do
    ss -ltn 2>/dev/null | grep -q ":${port}[[:space:]]" && return 0
    sleep 1
  done
  return 1
}

GEN_URI="http://localhost:$GEN_MASTER_PORT"
EVAL_URI="http://localhost:$EVAL_MASTER_PORT"
GEN_PID=$(start_master "$GEN_MASTER_PORT" "$GEN_URI" "/tmp/${RUN_PREFIX}_gen_master.log")
EVAL_PID=$(start_master "$EVAL_MASTER_PORT" "$EVAL_URI" "/tmp/${RUN_PREFIX}_eval_master.log")
wait_port "$GEN_MASTER_PORT" && wait_port "$EVAL_MASTER_PORT" || { echo "ROS master startup failed" >&2; exit 5; }
printf 'cell,prefix,wave_seed,noise_seed,hs,dir_deg,noise_per_frame,noise_layout,offset_hs,filter_tag,shadow_threshold_sigma,shadow_max_model_age_sec,shadow_min_wave_support,converge_sec,measure_sec,measurement_start_sec,enabled,rows,status\n' > "$MANIFEST"

start_recorders() {
  local prefix="$1" spec name topic pid
  RECORDER_PIDS=""
  for spec in \
    "noise_truth_diag:/wave/noise_truth_diag" \
    "noise_shadow_diag:/wave/noise_shadow_diag" \
    "noise_shadow_labels:/wave/noise_shadow_labels" \
    "noise_shadow_scores:/wave/noise_shadow_scores" \
    "lse_spectrum:/wave/lse_spectrum" \
    "lse_spectrum_shadow:/wave/lse_spectrum_shadow" \
    "probe_grid:/wave/probe_grid_params"; do
    name="${spec%%:*}"; topic="${spec#*:}"
    ROS_MASTER_URI="$EVAL_URI" rostopic echo -p "$topic" > "$OUT/${prefix}_${name}.csv" 2> "/tmp/${prefix}_${name}.err" &
    pid=$!
    RECORDER_PIDS="$RECORDER_PIDS $pid"
  done
}

stop_recorders() {
  local pid
  for pid in $RECORDER_PIDS; do kill -INT "$pid" 2>/dev/null || true; done
  for pid in $RECORDER_PIDS; do wait "$pid" 2>/dev/null || true; done
  RECORDER_PIDS=""
}

index=0
while IFS=, read -r cell enabled wave_seed noise_seed hs dir k layout offset ftag converge measure _; do
  case "$cell" in ""|cell|\#*) continue ;; esac
  [[ "$enabled" == "1" ]] || continue
  index=$((index + 1))
  prefix="${RUN_PREFIX}_${cell}"
  converge="${CONVERGE_OVERRIDE:-$converge}"
  measure="${MEASURE_OVERRIDE:-$measure}"
  if [[ "$k" -gt 0 ]]; then
    noise_args=(noise_enable:=true noise_mode:=above_surface "noise_layout:=$layout" "noise_per_frame:=$k" "noise_offset_min_hs:=$offset" "noise_offset_max_hs:=$offset" "noise_seed:=$noise_seed")
    truth_count="$k"
  else
    noise_args=(noise_enable:=false "noise_seed:=$noise_seed")
    truth_count=0
  fi
  read -r -a fargs <<< "$(filter_args "$ftag")"
  echo "[$index] $prefix Hs=$hs dir=$dir K=$k layout=$layout offset=$offset filter=$ftag seed=$wave_seed/$noise_seed"
  cd "$TUT" || exit 6
  ROS_MASTER_URI="$GEN_URI" setsid roslaunch chapter10_tutorials wave_gen_local_r210.launch \
    "hs:=$hs" "dir_deg:=$dir" "ochi_phase_seed:=$wave_seed" \
    gen_length_x:=6 x_offset:=-3 width_y:=6 n_points:=36 \
    ochi_lambda1:=1.5 ochi_lambda2:=3.0 ochi_tp_ratio:=2.0 ochi_frac2:=0.35 n_components:=10 \
    udp_ip:=127.0.0.1 "udp_port:=$UDP_CLOUD_PORT" "udp_params_port:=$UDP_PARAMS_PORT" \
    "${noise_args[@]}" > "/tmp/${prefix}_gen.log" 2>&1 < /dev/null &
  CELL_GEN_PID=$!
  ROS_MASTER_URI="$EVAL_URI" setsid roslaunch chapter10_tutorials wave_udp_eval.launch \
    "csv_prefix:=$prefix" x_min:=-3 x_max:=3 y_min:=-3 y_max:=3 \
    "udp_cloud_port:=$UDP_CLOUD_PORT" "udp_params_port:=$UDP_PARAMS_PORT" \
    noise_truth_tracking_enable:=true "noise_truth_count:=$truth_count" \
    noise_shadow_enable:=true "noise_shadow_residual_threshold_sigma:=$SHADOW_THRESHOLD_SIGMA" \
    "noise_shadow_max_model_age_sec:=$SHADOW_MAX_MODEL_AGE_SEC" \
    "noise_shadow_min_wave_support:=$SHADOW_MIN_WAVE_SUPPORT" \
    "zc_probe_radii:=$PROBE_R" zc_probe_min_points:=1 \
    rviz_enable:=false foxglove_enable:=false "${fargs[@]}" \
    > "/tmp/${prefix}_eval.log" 2>&1 < /dev/null &
  CELL_EVAL_PID=$!
  sleep 15
  start_recorders "$prefix"
  measurement_start_sec=$(python3 -c "import time; print('%.6f' % (time.time() + float('$converge')))" )
  sleep "$converge"
  sleep "$measure"
  stop_recorders
  rows=0
  [[ -f "$OUT/${prefix}_series.csv" ]] && rows=$(($(wc -l < "$OUT/${prefix}_series.csv") - 1))
  printf '%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' \
    "$cell" "$prefix" "$wave_seed" "$noise_seed" "$hs" "$dir" "$k" "$layout" "$offset" "$ftag" "$SHADOW_THRESHOLD_SIGMA" "$SHADOW_MAX_MODEL_AGE_SEC" "$SHADOW_MIN_WAVE_SUPPORT" "$converge" "$measure" "$measurement_start_sec" "$enabled" "$rows" "recorded" >> "$MANIFEST"
  stop_group "$CELL_GEN_PID"
  stop_group "$CELL_EVAL_PID"
  CELL_GEN_PID=""
  CELL_EVAL_PID=""
  sleep 3
done < "$PLAN"

echo "completed $index active cells; manifest=$MANIFEST"
