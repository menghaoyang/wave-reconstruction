#!/bin/bash
# R5.8：用 5× 快进时钟补 R5.7 缺失的 seed（默认 h05 × 5/10 Hz × 4 变体 × 6 新 seed = 48 格）。
# 每格完整链路：双 master + 共同 T0 快进时钟 + 生成端 + UDP 评估栈 + CSV/真值分量录制。
#
# 用法: run_round5_8_seed_extend.sh [speed] [seeds] [rates] [variants] [cells]
#   默认 speed=5, seeds="44 45 46 47 48 49", rates="5 10",
#        variants="BASE3 RAW TIME04 PARABOLA", cells="h05"
# 产物: wave_eval/<prefix>_<cell>_f<rate>_<variant>_s<seed>_series.csv
#       （注：前缀与 R5.7 分析器的 glob 兼容，见 run 结束时的 manifest）
set -u

SPEED=${1:-5}
SEEDS=${2:-"44 45 46 47 48 49"}
RATES=${3:-"5 10"}
VARIANTS=${4:-"BASE3 RAW TIME04 PARABOLA"}
CELLS=${5:-"h05"}

WS=/home/ouc/catkin_ws
TUT="$WS/src/chapter10_tutorials"
OUT="$WS/wave_eval"
GEN_MASTER_PORT=11399
REC_MASTER_PORT=11398
GEN_URI="http://localhost:$GEN_MASTER_PORT"
REC_URI="http://localhost:$REC_MASTER_PORT"
UDP_CLOUD_PORT=5020
UDP_PARAMS_PORT=5021
SIM_WARMUP=90      # 生成端单独预热（仿真秒）
SIM_MEASURE=660    # 评估栈运行时长（仿真秒），覆盖分析窗口 [300,600]

RUN_PREFIX="r58_$(date +%Y%m%d_%H%M%S)"
MAIN_LOG="/tmp/${RUN_PREFIX}_main.log"
MANIFEST="$OUT/${RUN_PREFIX}_manifest.csv"

export ROS_MASTER_URI="$REC_URI"
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "$WS/devel/setup.bash"
mkdir -p "$OUT"

PAT="wave_gen_local_r210.launch|wave_udp_eval.launch|fast_clock.py|roscore -p $GEN_MASTER_PORT|roscore -p $REC_MASTER_PORT|rosmaster --core -p $GEN_MASTER_PORT|rosmaster --core -p $REC_MASTER_PORT"

log() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$MAIN_LOG"; }

stop_all() {
  local p i
  for p in $(pgrep -f "$PAT"); do kill -INT "$p" 2>/dev/null; done
  for i in $(seq 1 10); do sleep 1; pgrep -f "$PAT" >/dev/null 2>&1 || break; done
  for p in $(pgrep -f "$PAT"); do kill -TERM "$p" 2>/dev/null; done
  sleep 2
  for p in $(pgrep -f "$PAT"); do kill -KILL "$p" 2>/dev/null; done
  sleep 2
}

variant_args() {
  case "$1" in
    BASE3) echo "3 0.0 false" ;;
    RAW) echo "0 0.0 false" ;;
    TIME04) echo "0 0.4 false" ;;
    PARABOLA) echo "0 0.0 true" ;;
    *) return 1 ;;
  esac
}

cell_hs() { case "$1" in h40) echo 4.0;; h05) echo 0.5;; *) return 1;; esac; }

wait_sim() { sleep "$(awk "BEGIN{printf \"%.2f\", $1/$SPEED}")"; }

run_cell() {
  local cell=$1 rate=$2 variant=$3 seed=$4
  local hs window seconds interp prefix
  hs=$(cell_hs "$cell") || return 1
  read -r window seconds interp <<< "$(variant_args "$variant")" || return 1
  prefix="${RUN_PREFIX}_s${seed}_${cell}_f${rate}_${variant}"

  log "cell start: $cell f${rate} $variant seed=$seed prefix=$prefix"
  stop_all
  rm -f "$OUT/${prefix}_series.csv" "$OUT/${prefix}_gen_components.csv"

  ROS_MASTER_URI="$GEN_URI" setsid nohup roscore -p "$GEN_MASTER_PORT" > "/tmp/${prefix}_gen_master.log" 2>&1 < /dev/null &
  ROS_MASTER_URI="$REC_URI" setsid nohup roscore -p "$REC_MASTER_PORT" > "/tmp/${prefix}_rec_master.log" 2>&1 < /dev/null &
  local i ok_g=0 ok_r=0
  for i in $(seq 1 30); do
    ss -ltn 2>/dev/null | grep -q ":$GEN_MASTER_PORT " && ok_g=1
    ss -ltn 2>/dev/null | grep -q ":$REC_MASTER_PORT " && ok_r=1
    [[ "$ok_g" -eq 1 && "$ok_r" -eq 1 ]] && break
    sleep 1
  done
  if [[ "$ok_g" -ne 1 || "$ok_r" -ne 1 ]]; then
    log "cell FAIL(master): $prefix"; return 1
  fi

  local t0
  t0=$(awk "BEGIN{printf \"%.3f\", systime()+6}")
  ROS_MASTER_URI="$GEN_URI" setsid nohup python3 -u "$WS/tools/fast_clock.py" "$SPEED" 1200 50 "$t0" > "/tmp/${prefix}_clock_gen.log" 2>&1 < /dev/null &
  ROS_MASTER_URI="$REC_URI" setsid nohup python3 -u "$WS/tools/fast_clock.py" "$SPEED" 1200 50 "$t0" > "/tmp/${prefix}_clock_rec.log" 2>&1 < /dev/null &
  sleep 2
  ROS_MASTER_URI="$GEN_URI" rosparam set /use_sim_time true > /dev/null
  ROS_MASTER_URI="$REC_URI" rosparam set /use_sim_time true > /dev/null

  # 生成端
  cd "$TUT" || return 1
  ROS_MASTER_URI="$GEN_URI" setsid nohup roslaunch chapter10_tutorials wave_gen_local_r210.launch \
    hs:="$hs" dir_deg:=45.0 pub_rate_hz:="$rate" ochi_phase_seed:="$seed" phase_lock_to_start:=true \
    dir_spread_deg:=32.5 dir_n_sub:=3 \
    gen_length_x:=2.0 x_offset:=-1.0 width_y:=2.0 n_points:=4 \
    ochi_lambda1:=1.5 ochi_lambda2:=3.0 ochi_tp_ratio:=2.0 ochi_frac2:=0.35 n_components:=10 \
    udp_ip:=127.0.0.1 udp_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    > "/tmp/${prefix}_gen.log" 2>&1 < /dev/null &
  wait_sim "$SIM_WARMUP"

  # 评估栈
  local setting
  for setting in \
    "min_points 1" "min_points_soft 1" "tide_min_points 1" "sig_probe_min_points 1" \
    "probe_grid_spec_level_mode variance" "probe_grid_spec_window hann" "probe_grid_spec_tapers 1" \
    "lse_spec_enable false" "dir_lse_enable false"; do
    ROS_MASTER_URI="$REC_URI" rosparam set "/livox_wave_processor/${setting% *}" "${setting#* }" 2>/dev/null || true
  done
  cd "$WS" || return 1
  ROS_MASTER_URI="$REC_URI" setsid nohup roslaunch chapter10_tutorials wave_udp_eval.launch \
    csv_prefix:="$prefix" udp_cloud_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    x_min:=-3.0 x_max:=3.0 y_min:=-3.0 y_max:=3.0 zc_max_period:=25.0 \
    zc_probe_centers:=0.0,0.0 zc_probe_radii:=1.5 probe_grid_nx:=1 probe_grid_ny:=1 \
    zc_probe_adaptive_enable:=false zc_probe_min_points:=1 \
    zc_smooth_window:="$window" zc_smooth_window_sec:="$seconds" zc_extrema_interp_enable:="$interp" \
    rviz_enable:=false foxglove_enable:=false hs_apod_enable:=false zc_h13_cal_enable:=false \
    > "/tmp/${prefix}_launch.log" 2>&1 < /dev/null &
  sleep 4

  # 真值分量（从生成端 master 录，分析器需要）
  ROS_MASTER_URI="$GEN_URI" timeout $(( SIM_MEASURE / SPEED + 30 )) rostopic echo -p /wave/params_gen \
    > "$OUT/${prefix}_gen_components.csv" 2> "/tmp/${prefix}_gencomp.err" &
  local gc_pid=$!

  wait_sim "$SIM_MEASURE"
  kill -INT "$gc_pid" 2>/dev/null || true
  wait "$gc_pid" 2>/dev/null || true
  sleep 1

  local rows gcrow status
  rows=$(($(wc -l < "$OUT/${prefix}_series.csv" 2>/dev/null || echo 2) - 2))
  gcrow=$(($(wc -l < "$OUT/${prefix}_gen_components.csv" 2>/dev/null || echo 2) - 2))
  if [[ "$rows" -gt 400 && "$gcrow" -gt 100 ]]; then status=OK; else status=THIN; fi
  log "cell done: $prefix series_rows=$rows gencomp_rows=$gcrow -> $status"
  echo "${prefix},${cell},${rate},${variant},${seed},${rows},${gcrow},${status}" >> "$MANIFEST"

  stop_all
  [[ "$status" == "OK" ]]
}

main() {
  : > "$MAIN_LOG"
  echo "prefix,cell,rate,variant,seed,series_rows,gencomp_rows,status" > "$MANIFEST"
  log "R5.8 seed extension start: speed=${SPEED}x cells=$CELLS rates=$RATES variants=$VARIANTS seeds=$SEEDS"
  log "plan: $(echo "$CELLS" | wc -w) cells x $(echo "$RATES" | wc -w) rates x $(echo "$VARIANTS" | wc -w) variants x $(echo "$SEEDS" | wc -w) seeds"
  local cell rate variant seed total=0 ok=0
  for cell in $CELLS; do
    for rate in $RATES; do
      for variant in $VARIANTS; do
        for seed in $SEEDS; do
          total=$((total + 1))
          if run_cell "$cell" "$rate" "$variant" "$seed"; then ok=$((ok + 1)); fi
          log "progress: $ok/$total OK"
        done
      done
    done
  done
  log "R5.8 DONE total=$total ok=$ok manifest=$MANIFEST"
  echo "R58_DONE_OK=$ok TOTAL=$total"
}

main "$@"
