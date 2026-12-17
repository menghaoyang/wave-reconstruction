#!/bin/bash
# R6.13：平台运动 + 动态补偿 十口径精度矩阵（单 master，生成端直连重建端）。
#
# 三态配对（波形分量、采样种子、采样位置序列完全一致）：
#   A_static       rot_enable=false 补偿=false  ← 静止基线
#   B_motion       rot_enable=true  补偿=false  ← 平台有运动、不补偿
#   C_motion_comp  rot_enable=true  补偿=true   ← 平台有运动、开动态补偿
#
# 姿态注入用 sine（连续、可复现），不用逐帧随机跳变——后者是“抖动噪声”，
# 会把补偿评估与姿态采样噪声混在一起。rot_apply_sense=sensor 与发布角度自洽。
#
# 用法: run_motion_matrix.sh [CASES]
#   CASES: all（默认，h40L h40S h05L h05S）或子集
# 环境变量:
#   SIM_WARMUP=60 / SIM_MEASURE=540 / RUN_PREFIX / ROT_AMP / ROT_FREQ / DRYRUN=1
set -u

CASES_SPEC=${1:-all}
WS=/home/ouc/catkin_ws
OUT="$WS/wave_eval"
MASTER_PORT=11397
export ROS_MASTER_URI="http://localhost:$MASTER_PORT"
SIM_WARMUP=${SIM_WARMUP:-60}
SIM_MEASURE=${SIM_MEASURE:-540}
RUN_PREFIX=${RUN_PREFIX:-r613motion}
DRYRUN=${DRYRUN:-0}
PROBE_NX=${PROBE_NX:-3}
PROBE_NY=${PROBE_NY:-3}
PROBE_RADII=${PROBE_RADII:-1.0}
GRID_PERIOD=${GRID_PERIOD:-10.0}
SIG_USE_GRID=${SIG_USE_GRID:-true}
SIG_RADIUS=${SIG_RADIUS:-2.0}
SIG_SIGMA=${SIG_SIGMA:-1.0}
ROT_AMP=${ROT_AMP:-"[2.0,2.0,0.0]"}
ROT_FREQ=${ROT_FREQ:-"[0.05,0.07,0.0]"}
GEN_RATE=${GEN_RATE:-5.0}

PAT="wave_irregular_publisher.py|wave_motion_eval.launch|roscore -p $MASTER_PORT|rosmaster --core -p $MASTER_PORT|wave_reconstruction|livox_wave_processor|wave_estimators_csv"

# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "$WS/devel/setup.bash"
mkdir -p "$OUT"
MAIN_LOG="/tmp/${RUN_PREFIX}_main.log"
MANIFEST="$OUT/${RUN_PREFIX}_manifest.csv"
LOCK="$OUT/.motion_runner.lock"

if [[ -e "$LOCK" ]]; then
  lpid=$(cat "$LOCK" 2>/dev/null)
  if [[ -n "$lpid" ]] && kill -0 "$lpid" 2>/dev/null; then
    echo "[R6.13] 另一个运行器已在运行 (pid=$lpid)，拒绝并发" >&2
    exit 3
  fi
fi
echo $$ > "$LOCK"
trap 'rm -f "$LOCK"' EXIT INT TERM

log() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$MAIN_LOG"; }

stop_all() {
  local p i
  for p in $(pgrep -f "$PAT"); do kill -INT "$p" 2>/dev/null; done
  for i in $(seq 1 8); do sleep 1; pgrep -f "$PAT" >/dev/null 2>&1 || break; done
  for p in $(pgrep -f "$PAT"); do kill -TERM "$p" 2>/dev/null; done
  sleep 2
  for p in $(pgrep -f "$PAT"); do kill -KILL "$p" 2>/dev/null; done
  sleep 2
}

case_params() {
  case "$1" in
    h40L) echo "h40 long 4.0 0.0 1" ;;
    h40S) echo "h40 short 4.0 32.5 3" ;;
    h05L) echo "h05 long 0.5 0.0 1" ;;
    h05S) echo "h05 short 0.5 32.5 3" ;;
    *) return 1 ;;
  esac
}

state_params() {
  case "$1" in
    A_static) echo "false false" ;;
    B_motion) echo "true false" ;;
    C_motion_comp) echo "true true" ;;
    *) return 1 ;;
  esac
}

set_generator_params() {
  local rot_enable=$1
  rosparam set /wave_motion_pub/rate "$GEN_RATE"
  rosparam set /wave_motion_pub/topic /livox/lidar
  rosparam set /wave_motion_pub/frame_id livox_frame
  rosparam set /wave_motion_pub/length_x 6.0
  rosparam set /wave_motion_pub/width_y 6.0
  # 采样域居中于原点：重建端 x_min/x_max=±3.1 会裁掉域外点。
  # 若不设 x_offset，历史实现的 x∈[0,6] 会被裁成 [0,3.1]（半径被砍一半），
  # ZC H1/3 与 probe 测向同时跑偏。
  rosparam set /wave_motion_pub/x_offset -3.0
  rosparam set /wave_motion_pub/dx 0.25
  rosparam set /wave_motion_pub/dy 0.25
  rosparam set /wave_motion_pub/random_sampling true
  rosparam set /wave_motion_pub/sampling_mode uniform
  rosparam set /wave_motion_pub/n_points 36
  rosparam set /wave_motion_pub/resample_each_frame true
  rosparam set /wave_motion_pub/sample_seed 50
  # 关闭 -15°/-10 m 固定变换：否则波面不在水平面，真值坐标系不成立
  rosparam set /wave_motion_pub/fixed_transform_enable false
  # 背波面/噪声全关：运动矩阵只考察姿态与补偿，不同时改变观测质量
  rosparam set /wave_motion_pub/backface_enable false
  rosparam set /wave_motion_pub/noise_enable false
  rosparam set /wave_motion_pub/rot_enable "$rot_enable"
  rosparam set /wave_motion_pub/rot_topic /wave/rot_angles
  rosparam set /wave_motion_pub/rot_apply_sense sensor
  rosparam set /wave_motion_pub/rot_signal_mode sine
  rosparam set /wave_motion_pub/rot_sine_amp_deg "$ROT_AMP"
  rosparam set /wave_motion_pub/rot_sine_freq_hz "$ROT_FREQ"
  rosparam set /wave_motion_pub/rot_max_deg "[3.0,3.0,0.0]"
  rosparam set /wave_motion_pub/rot_seed 7
  rosparam set /wave_motion_pub/rot_each_frame true
  rosparam set /wave_motion_pub/rot_from_wave_enable false
  rosparam set /wave_motion_pub/params_topic /wave/params_gen
  rosparam set /wave_motion_pub/summary_topic /wave/summary_gen
  rosparam set /wave_motion_pub/h13_topic /wave/summary_gen_h13
}

set_eval_params() {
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
    "analyze_grid_enable false"; do
    rosparam set "/livox_wave_processor/${setting% *}" "${setting#* }" 2>/dev/null || true
  done
}

# 序列有效性门槛：防止再出现“整表 NaN 却记 OK”的事故
check_series() {
  /usr/bin/python3 - "$1" <<'PY'
import csv, math, sys
path = sys.argv[1]
try:
    rows = list(csv.DictReader(open(path, encoding="utf-8", errors="ignore")))
except OSError:
    print("NODATA")
    raise SystemExit
if not rows:
    print("NODATA")
    raise SystemExit
def ok(key):
    n = 0
    for r in rows:
        try:
            if math.isfinite(float(r.get(key, "nan"))):
                n += 1
        except (TypeError, ValueError):
            pass
    return n
need = ("gen_hs_m", "zc_h13_m", "hs_4sigma_ts_m", "hs_tdsig_m")
bad = [k for k in need if ok(k) < max(5, len(rows) // 4)]
print("OK" if not bad else "BAD:" + ",".join(bad))
PY
}

run_cell() {
  local tag=$1 cell=$2 crest=$3 hs=$4 spread=$5 nsub=$6 state=$7 rot_enable=$8 comp=$9
  local prefix="${RUN_PREFIX}_${tag}_${state}"

  if [[ "$DRYRUN" == "1" ]]; then
    echo "DRYRUN $prefix hs=$hs $crest spread=$spread rot=$rot_enable comp=$comp amp=$ROT_AMP freq=$ROT_FREQ measure=${SIM_MEASURE}s"
    return 0
  fi

  log "cell start: $prefix (hs=$hs $crest rot=$rot_enable comp=$comp)"
  stop_all
  local f
  for f in series lse_spectrum probe_dir grad_dir params_tp_dual probe_grid timing gen_components zc_probe; do
    rm -f "$OUT/${prefix}_${f}.csv"
  done

  setsid nohup roscore -p "$MASTER_PORT" > "/tmp/${prefix}_master.log" 2>&1 < /dev/null &
  local i ok=0
  for i in $(seq 1 30); do
    ss -ltn 2>/dev/null | grep -q ":$MASTER_PORT " && ok=1 && break
    sleep 1
  done
  [[ "$ok" -eq 1 ]] || { log "master 启动失败: $prefix"; return 1; }

  /usr/bin/python3 "$WS/tools/make_motion_components.py" --hs "$hs" --spread "$spread" \
    --nsub "$nsub" --seed 50 --node wave_motion_pub \
    --out "/tmp/${prefix}_comps.yaml" > /dev/null || return 1
  rosparam load "/tmp/${prefix}_comps.yaml" || return 1
  set_generator_params "$rot_enable"
  set_eval_params

  local pids=""
  setsid nohup rosrun chapter10_tutorials wave_irregular_publisher.py \
    __name:=wave_motion_pub > "/tmp/${prefix}_gen.log" 2>&1 < /dev/null &
  pids="$pids $!"
  sleep 4

  setsid nohup roslaunch chapter10_tutorials wave_motion_eval.launch \
    csv_prefix:="$prefix" rot_compensate_enable:="$comp" \
    rot_topic:=/wave/rot_angles rot_msg_type:=imu \
    imu_attitude_source:=orientation \
    rot_sync_enable:=false imu_zero_enable:=false \
    probe_grid_nx:="$PROBE_NX" probe_grid_ny:="$PROBE_NY" zc_probe_radii:="$PROBE_RADII" \
    zc_max_period:=25.0 zc_smooth_window:=3 zc_smooth_window_sec:=0.0 \
    zc_extrema_interp_enable:=true \
    > "/tmp/${prefix}_launch.log" 2>&1 < /dev/null &
  pids="$pids $!"
  sleep 8

  local spec name topic
  for spec in "lse_spectrum:/wave/lse_spectrum" "probe_dir:/wave/probe_dir" \
              "grad_dir:/wave/grad_dir" "params_tp_dual:/wave/params_tp_dual" \
              "probe_grid:/wave/probe_grid_params" "timing:/wave/reconstruction_timing" \
              "zc_probe:/wave/zc_probe_diagnostics"; do
    name="${spec%%:*}"; topic="${spec#*:}"
    setsid nohup rostopic echo -p "$topic" > "$OUT/${prefix}_${name}.csv" 2>/dev/null < /dev/null &
    pids="$pids $!"
  done
  setsid nohup rostopic echo -p /wave/params_gen \
    > "$OUT/${prefix}_gen_components.csv" 2>/dev/null < /dev/null &
  pids="$pids $!"

  sleep "$SIM_WARMUP"
  local t0=$SECONDS
  sleep "$SIM_MEASURE"
  local elapsed=$(( SECONDS - t0 ))
  for i in $pids; do kill -INT "$i" 2>/dev/null; done
  sleep 1
  for i in $pids; do kill -TERM "$i" 2>/dev/null; done
  sleep 1

  local verdict
  verdict=$(check_series "$OUT/${prefix}_series.csv")

  local line
  line=$(/usr/bin/python3 "$WS/tools/r59_cell_stats.py" --prefix "$prefix" --tag "$tag" \
    --cell "$cell" --crest "$crest" --rate "$GEN_RATE" --variant "$state" --seed 50 \
    --measure-sec "$elapsed" --speed 1 --lse-period 20.0 \
    --launch-log "/tmp/${prefix}_launch.log" 2>&1)
  if [[ "$verdict" != "OK" ]]; then
    line="$(echo "$line" | sed 's/,OK$/,INVALID/')"
    log "cell INVALID: $prefix series=$verdict"
  fi
  log "cell done: $line"
  echo "$line" >> "$MANIFEST"

  stop_all
  [[ "$verdict" == "OK" ]]
}

main() {
  : > "$MAIN_LOG"
  if [[ "$DRYRUN" != "1" ]]; then
    echo "prefix,tag,cell,crest,rate,variant,seed,rows_series,rows_lse,rows_probe_dir,rows_grad_dir,timing_p50_ms,timing_p95_ms,l1_frames,l5_frames,loss_pct,max_inflight_lost,status" > "$MANIFEST"
  fi
  local cases
  if [[ "$CASES_SPEC" == "all" ]]; then cases="h40L h40S h05L h05S"; else cases="$CASES_SPEC"; fi
  local total=0 ok=0 tag cell crest hs spread nsub state rot comp
  log "R6.13 motion matrix start cases=[$cases] warmup=${SIM_WARMUP}s measure=${SIM_MEASURE}s amp=$ROT_AMP freq=$ROT_FREQ"
  for tag in $cases; do
    read -r cell crest hs spread nsub <<< "$(case_params "$tag")" || continue
    for state in A_static B_motion C_motion_comp; do
      read -r rot comp <<< "$(state_params "$state")"
      total=$((total + 1))
      if run_cell "$tag" "$cell" "$crest" "$hs" "$spread" "$nsub" "$state" "$rot" "$comp"; then
        ok=$((ok + 1))
      fi
      log "progress: $ok/$total"
    done
  done
  log "R6.13 DONE total=$total ok=$ok manifest=$MANIFEST"
  echo "R613_DONE_OK=$ok TOTAL=$total"
}

main "$@"
