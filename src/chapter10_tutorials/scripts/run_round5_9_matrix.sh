#!/bin/bash
# R5.9：plan 驱动的统一几何实验矩阵（6×6 m / 36 点 / 3×3 探针 r=1 m，5× 快钟）。
#
# 用法: run_round5_9_matrix.sh <plan.csv> [speed]
#   PLANS 在 src/chapter10_tutorials/scripts/plans/（由 tools/make_r59_plans.py 生成）
#   环境变量:
#     SIM_WARMUP=90   生成端预热（仿真秒）
#     SIM_MEASURE=660 评估栈运行时长（仿真秒）
#     DRYRUN=1        只打印每格参数串，无副作用
#     RUN_PREFIX=...  产物前缀（默认 r59_<时间戳>）
#
# 产物: wave_eval/<prefix>_series|_lse_spectrum|_lse_spec_calib|_probe_dir|
#       _grad_dir|_params_tp_dual|_probe_grid|_timing|_gen_components.csv
#       wave_eval/<prefix>_manifest.csv
set -u

PLAN=${1:?usage: run_round5_9_matrix.sh <plan.csv> [speed]}
SPEED=${2:-5}
WS=/home/ouc/catkin_ws
TUT="$WS/src/chapter10_tutorials"
OUT="$WS/wave_eval"
GEN_MASTER_PORT=11399
REC_MASTER_PORT=11398
GEN_URI="http://localhost:$GEN_MASTER_PORT"
REC_URI="http://localhost:$REC_MASTER_PORT"
UDP_CLOUD_PORT=5020
UDP_PARAMS_PORT=5021
SIM_WARMUP=${SIM_WARMUP:-90}
SIM_MEASURE=${SIM_MEASURE:-660}
PROBE_NX=${PROBE_NX:-3}
PROBE_NY=${PROBE_NY:-3}
PROBE_RADII=${PROBE_RADII:-1.0}
PROBE_CENTERS=${PROBE_CENTERS:-}
ZC_WINDOW=${ZC_WINDOW:-300.0}
GRID_PERIOD=${GRID_PERIOD:-10.0}
# SIG 探针：默认高斯点云探针在 1 点/m² 下每帧不足 1 点 → 序列被饿死。
# 改用网格插值探针（同一物理量，估计路径不同），半径覆盖 ~1 个分格。
SIG_USE_GRID=${SIG_USE_GRID:-true}
SIG_RADIUS=${SIG_RADIUS:-2.0}
SIG_SIGMA=${SIG_SIGMA:-1.0}
# 时域 4σ：hs_4sigma_m（栅格）实测全程 nan，开启栅格分析只会降速（丢帧 3.7%），
# 故关掉；时域 4σ 改用 hs_4sigma_ts_m（探针时序 4σ，实测 3.9 vs 真值 4.0）。
ANALYZE_GRID=${ANALYZE_GRID:-false}
DRYRUN=${DRYRUN:-0}
RUN_PREFIX=${RUN_PREFIX:-"r59_$(date +%Y%m%d_%H%M%S)"}
MAIN_LOG="/tmp/${RUN_PREFIX}_main.log"
MANIFEST="$OUT/${RUN_PREFIX}_manifest.csv"

export ROS_MASTER_URI="$REC_URI"
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "$WS/devel/setup.bash"
mkdir -p "$OUT"

# R5.9 事故防护：两批并发会互相 stop_all 杀掉对方的节点（2026-11-05 实际发生过，
# 两批帧数只有正常值的一半）。用 pid 锁硬阻断。
LOCK="$OUT/.r59_runner.lock"
if [[ -e "$LOCK" ]]; then
  lpid=$(cat "$LOCK" 2>/dev/null)
  if [[ -n "$lpid" ]] && kill -0 "$lpid" 2>/dev/null; then
    echo "[R5.9] 另一个运行器已在运行 (pid=$lpid)，拒绝并发启动" >&2
    exit 3
  fi
  echo "[R5.9] 清理陈旧的锁文件 (pid=$lpid 已不在)" >&2
fi
echo $$ > "$LOCK"
trap 'rm -f "$LOCK"' EXIT INT TERM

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

wait_sim() { sleep "$(awk "BEGIN{printf \"%.2f\", $1/$SPEED}")"; }

run_cell() {
  local tag=$1 cell=$2 crest=$3 hs=$4 spread=$5 nsub=$6 rate=$7 variant=$8 seed=$9
  local window seconds interp prefix
  read -r window seconds interp <<< "$(variant_args "$variant")" || return 1
  prefix="${RUN_PREFIX}_s${seed}_${tag}_f${rate}_${variant}"

  if [[ "$DRYRUN" == "1" ]]; then
    echo "DRYRUN $prefix hs=$hs crest=$crest spread=$spread nsub=$nsub rate=$rate win=$window/${seconds}s interp=$interp"
    return 0
  fi

  log "cell start: $prefix (hs=$hs crest=$crest rate=$rate $variant seed=$seed)"
  stop_all
  for f in series lse_spectrum lse_spec_calib probe_dir grad_dir params_tp_dual probe_grid timing gen_components; do
    rm -f "$OUT/${prefix}_${f}.csv"
  done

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

  # 生成端：统一几何 6×6 m / 36 点
  cd "$TUT" || return 1
  ROS_MASTER_URI="$GEN_URI" setsid nohup roslaunch chapter10_tutorials wave_gen_local_r210.launch \
    hs:="$hs" dir_deg:=45.0 pub_rate_hz:="$rate" ochi_phase_seed:="$seed" phase_lock_to_start:=true \
    dir_spread_deg:="$spread" dir_n_sub:="$nsub" \
    gen_length_x:=6.0 x_offset:=-3.0 width_y:=6.0 n_points:=36 \
    ochi_lambda1:=1.5 ochi_lambda2:=3.0 ochi_tp_ratio:=2.0 ochi_frac2:=0.35 n_components:=10 \
    udp_ip:=127.0.0.1 udp_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    > "/tmp/${prefix}_gen.log" 2>&1 < /dev/null &
  wait_sim "$SIM_WARMUP"

  # 评估栈参数（节点构造时读取，必须在 roslaunch 之前 set）
  local setting
  for setting in \
    "min_points 1" "min_points_soft 1" "tide_min_points 1" "sig_probe_min_points 1" \
    "probe_grid_spec_level_mode variance" "probe_grid_spec_window hann" "probe_grid_spec_tapers 1" \
    "lse_spec_enable true" "dir_lse_enable false" "lse_spec_sigma_enable false" \
    "lse_spec_period 20.0" "lse_spec_window_sec 120.0" "lse_spec_dir_window_sec 90.0" \
    "lse_spec_scan_step_deg 6.0" "lse_spec_dir_decim_hz 2.0" "dir_lse_buf_max 12000" \
    "grad_dir_enable true" "zc_probe_dir_enable true" "lse_inline_fallback false" \
    "probe_grid_period $GRID_PERIOD" \
    "sig_probe_use_grid $SIG_USE_GRID" "sig_probe_radius $SIG_RADIUS" "sig_probe_sigma $SIG_SIGMA" \
    "analyze_grid_enable $ANALYZE_GRID"; do
    ROS_MASTER_URI="$REC_URI" rosparam set "/livox_wave_processor/${setting% *}" "${setting#* }" 2>/dev/null || true
  done

  cd "$WS" || return 1
  ROS_MASTER_URI="$REC_URI" setsid nohup roslaunch chapter10_tutorials wave_udp_eval.launch \
    csv_prefix:="$prefix" udp_cloud_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    x_min:=-3.1 x_max:=3.1 y_min:=-3.1 y_max:=3.1 zc_max_period:=25.0 zc_window_sec:="$ZC_WINDOW" \
    probe_grid_nx:="$PROBE_NX" probe_grid_ny:="$PROBE_NY" zc_probe_radii:="$PROBE_RADII" \
    zc_probe_centers:="$PROBE_CENTERS" \
    zc_probe_adaptive_enable:=false zc_probe_min_points:=1 \
    zc_smooth_window:="$window" zc_smooth_window_sec:="$seconds" zc_extrema_interp_enable:="$interp" \
    rviz_enable:=false foxglove_enable:=false hs_apod_enable:=false zc_h13_cal_enable:=false \
    > "/tmp/${prefix}_launch.log" 2>&1 < /dev/null &
  sleep 4

  # 逐格记录
  local spec name topic pids=""
  for spec in \
    "lse_spectrum:/wave/lse_spectrum" "lse_spec_calib:/wave/lse_spec_calib" \
    "probe_dir:/wave/probe_dir" "grad_dir:/wave/grad_dir" \
    "params_tp_dual:/wave/params_tp_dual" "probe_grid:/wave/probe_grid_params" \
    "timing:/wave/reconstruction_timing"; do
    name="${spec%%:*}"; topic="${spec#*:}"
    ROS_MASTER_URI="$REC_URI" rostopic echo -p "$topic" > "$OUT/${prefix}_${name}.csv" 2>/dev/null &
    pids="$pids $!"
  done
  ROS_MASTER_URI="$GEN_URI" timeout $(( SIM_MEASURE / SPEED + 30 )) rostopic echo -p /wave/params_gen \
    > "$OUT/${prefix}_gen_components.csv" 2> "/tmp/${prefix}_gencomp.err" &
  pids="$pids $!"

  wait_sim "$SIM_MEASURE"
  for p in $pids; do kill -INT "$p" 2>/dev/null; done
  sleep 1
  for p in $pids; do kill -TERM "$p" 2>/dev/null; done
  sleep 1

  local line
  line=$(python3 "$WS/tools/r59_cell_stats.py" --prefix "$prefix" --tag "$tag" --cell "$cell" \
    --crest "$crest" --rate "$rate" --variant "$variant" --seed "$seed" \
    --measure-sec "$SIM_MEASURE" --speed "$SPEED" --lse-period 20.0 \
    --launch-log "/tmp/${prefix}_launch.log" 2>&1)
  log "cell done: $line"
  echo "$line" >> "$MANIFEST"

  stop_all
  [[ "${line##*,}" == "OK" ]]
}

main() {
  : > "$MAIN_LOG"
  if [[ "$DRYRUN" != "1" ]]; then
    echo "prefix,tag,cell,crest,rate,variant,seed,rows_series,rows_lse,rows_probe_dir,rows_grad_dir,timing_p50_ms,timing_p95_ms,l1_frames,l5_frames,loss_pct,max_inflight_lost,status" > "$MANIFEST"
  fi
  local total=0 ok=0 tag cell crest hs spread nsub rate variant seed
  log "R5.9 start plan=$PLAN speed=${SPEED}x warmup=${SIM_WARMUP}s measure=${SIM_MEASURE}s prefix=$RUN_PREFIX"
  while IFS=, read -r tag cell crest hs spread nsub rate variant seed; do
    case "$tag" in ""|\#*|tag) continue ;; esac
    total=$((total + 1))
    if run_cell "$tag" "$cell" "$crest" "$hs" "$spread" "$nsub" "$rate" "$variant" "$seed"; then
      ok=$((ok + 1))
    fi
    log "progress: $ok/$total OK"
  done < "$PLAN"
  log "R5.9 DONE total=$total ok=$ok manifest=$MANIFEST"
  echo "R59_DONE_OK=$ok TOTAL=$total"
}

main "$@"
