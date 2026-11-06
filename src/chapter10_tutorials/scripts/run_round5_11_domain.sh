#!/bin/bash
# R5.11：点云区域连续变动实验运行器（连续臂 / 分格臂共用）
#
# 用法: run_round5_11_domain.sh <plan.csv> [speed_override]
#   环境变量:
#     SIM_WARMUP=90        生成端预热（仿真秒）
#     SIM_MEASURE=660      评估栈运行时长（仿真秒）
#     P_MAX=0.5            空帧率剔除阈值
#     BUF_MAX=32000        dir_lse_buf_max（>36 点必须放大，否则 LSE 窗被截）
#     DRYRUN=1             只打印每格参数，无副作用
#     RUN_PREFIX=...       产物前缀
#
# 计划表列: tag,hs,d1,d2,d3,d4,domain_duration,seed,clock
#   d1..d4 非空项按序拼成 domain_schedule；clock 为该格快进倍率。
set -u

PLAN=${1:?usage: run_round5_11_domain.sh <plan.csv> [speed_override]}
SPEED_OVERRIDE=${2:-}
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
P_MAX=${P_MAX:-0.5}
BUF_MAX=${BUF_MAX:-32000}
GEN_RATE=${GEN_RATE:-5.0}
DENSITY=${DENSITY:-1.0}
DRYRUN=${DRYRUN:-0}
RUN_PREFIX=${RUN_PREFIX:-"r511_$(date +%Y%m%d_%H%M%S)"}
MAIN_LOG="/tmp/${RUN_PREFIX}_main.log"
MANIFEST="$OUT/${RUN_PREFIX}_manifest.csv"

export ROS_MASTER_URI="$REC_URI"
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source "$WS/devel/setup.bash"
mkdir -p "$OUT"

LOCK="$OUT/.r511_runner.lock"
if [[ -e "$LOCK" ]]; then
  lpid=$(cat "$LOCK" 2>/dev/null)
  if [[ -n "$lpid" ]] && kill -0 "$lpid" 2>/dev/null; then
    echo "[R5.11] 另一个运行器已在运行 (pid=$lpid)，拒绝并发启动" >&2
    exit 3
  fi
  echo "[R5.11] 清理陈旧的锁文件 (pid=$lpid 已不在)" >&2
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
  sleep 1
}

wait_sim() { sleep "$(awk "BEGIN{printf \"%.2f\", $1/$2}")"; }

run_cell() {
  local tag=$1 hs=$2 dlist=$3 dur=$4 seed=$5 clock=$6
  local first_len prefix speed npts xoff measure_sec n_seg total_sim
  first_len=${dlist%%,*}
  speed=${SPEED_OVERRIDE:-$clock}
  prefix="${RUN_PREFIX}_${tag}"
  npts=$(awk "BEGIN{printf \"%d\", $first_len*$first_len*$DENSITY}")
  xoff=$(awk "BEGIN{printf \"%.2f\", -0.5*$first_len}")
  # 连续臂（dur>0，多段）的测量时长 = 每段时长 × 段数；单格臂用 SIM_MEASURE。
  measure_sec=$SIM_MEASURE
  n_seg=1
  if awk "BEGIN{exit !($dur > 0)}" 2>/dev/null; then
    n_seg=$(awk -F, '{print NF}' <<< "$dlist")
    measure_sec=$(awk "BEGIN{printf \"%d\", $dur*$n_seg}")
  fi
  # 阀门时钟必须覆盖 预热 + 测量，否则时钟会在中途停掉（仿真时间冻结）
  total_sim=$(awk "BEGIN{printf \"%d\", $SIM_WARMUP + $measure_sec + 120}")

  if [[ "$DRYRUN" == "1" ]]; then
    echo "DRYRUN $prefix hs=$hs domain=$dlist dur=$dur seed=$seed speed=${speed}x npts0=$npts"
    return 0
  fi

  log "cell start: $prefix (hs=$hs domain=$dlist dur=$dur seed=$seed ${speed}x)"
  stop_all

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
  ROS_MASTER_URI="$GEN_URI" setsid nohup python3 -u "$WS/tools/fast_clock.py" "$speed" "$total_sim" 50 "$t0" > "/tmp/${prefix}_clock_gen.log" 2>&1 < /dev/null &
  ROS_MASTER_URI="$REC_URI" setsid nohup python3 -u "$WS/tools/fast_clock.py" "$speed" "$total_sim" 50 "$t0" > "/tmp/${prefix}_clock_rec.log" 2>&1 < /dev/null &
  sleep 2
  ROS_MASTER_URI="$GEN_URI" rosparam set /use_sim_time true > /dev/null
  ROS_MASTER_URI="$REC_URI" rosparam set /use_sim_time true > /dev/null

  cd "$TUT" || return 1
  ROS_MASTER_URI="$GEN_URI" setsid nohup roslaunch chapter10_tutorials wave_gen_local_r210.launch \
    hs:="$hs" dir_deg:=45.0 pub_rate_hz:="$GEN_RATE" ochi_phase_seed:="$seed" phase_lock_to_start:=true \
    dir_spread_deg:=0.0 dir_n_sub:=1 \
    domain_schedule:="$dlist" domain_duration:="$dur" domain_density:="$DENSITY" \
    gen_length_x:="$first_len" x_offset:="$xoff" width_y:="$first_len" n_points:="$npts" \
    ochi_lambda1:=1.5 ochi_lambda2:=3.0 ochi_tp_ratio:=2.0 ochi_frac2:=0.35 n_components:=10 \
    udp_ip:=127.0.0.1 udp_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    > "/tmp/${prefix}_gen.log" 2>&1 < /dev/null &
  wait_sim "$SIM_WARMUP" "$speed"

  local setting
  for setting in \
    "min_points 1" "min_points_soft 1" "tide_min_points 1" \
    "zc_box_grid_enable true" "zc_box_p_max $P_MAX" \
    "zc_probe_adaptive_enable false" "zc_probe_min_points 1" \
    "dir_lse_buf_max $BUF_MAX" "lse_spec_enable true" "dir_lse_enable false" \
    "lse_spec_sigma_enable false" "lse_spec_period 20.0" \
    "grad_dir_enable true" "zc_probe_dir_enable true" "lse_inline_fallback false" \
    "probe_grid_spec_level_mode variance"; do
    ROS_MASTER_URI="$REC_URI" rosparam set "/livox_wave_processor/${setting% *}" "${setting#* }" 2>/dev/null || true
  done

  cd "$WS" || return 1
  # 预过滤开关**不覆盖**，保持 wave_udp_eval.launch 默认（与 R5.9 基线一致）。
  # 曾误以为 MAD 预过滤会吃掉约 6 成点，实为 box_diag 空帧率分母未同窗口截断
  # 造成的假象；[LAYER] 分层计数显示 L1_raw→L5_sigzc 点数恒定（16→16 / 36→36），
  # 即预过滤对逐帧随机撒点无实质损耗。
  ROS_MASTER_URI="$REC_URI" setsid nohup roslaunch chapter10_tutorials wave_udp_eval.launch \
    csv_prefix:="$prefix" udp_cloud_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    x_min:=-50.1 x_max:=50.1 y_min:=-50.1 y_max:=50.1 \
    zc_max_period:=25.0 zc_window_sec:=300.0 \
    zc_probe_radii:=1.0 zc_probe_centers:="" \
    zc_probe_adaptive_enable:=false zc_probe_min_points:=1 \
    zc_smooth_window:=3 zc_smooth_window_sec:=0.0 zc_extrema_interp_enable:=false \
    rviz_enable:=false foxglove_enable:=false hs_apod_enable:=false zc_h13_cal_enable:=false \
    > "/tmp/${prefix}_launch.log" 2>&1 < /dev/null &
  sleep 4

  local spec name topic pids=""
  for spec in \
    "lse_spectrum:/wave/lse_spectrum" "probe_dir:/wave/probe_dir" \
    "grad_dir:/wave/grad_dir" "params_tp_dual:/wave/params_tp_dual" \
    "probe_grid:/wave/probe_grid_params" "box_diag:/wave/box_diag" \
    "box_summary:/wave/box_summary" "timing:/wave/reconstruction_timing"; do
    name="${spec%%:*}"; topic="${spec#*:}"
    ROS_MASTER_URI="$REC_URI" rostopic echo -p "$topic" > "$OUT/${prefix}_${name}.csv" 2>/dev/null &
    pids="$pids $!"
  done
  local gen_timeout
  log "measure_sec=$measure_sec (dur=$dur n_seg=$n_seg total_sim=$total_sim)"
  gen_timeout=$(awk "BEGIN{printf \"%d\", $measure_sec/$speed + 30}")
  ROS_MASTER_URI="$GEN_URI" timeout "$gen_timeout" rostopic echo -p /wave/params_gen \
    > "$OUT/${prefix}_gen_components.csv" 2> "/tmp/${prefix}_gencomp.err" &
  pids="$pids $!"

  wait_sim "$measure_sec" "$speed"
  for p in $pids; do kill -INT "$p" 2>/dev/null; done
  sleep 1
  for p in $pids; do kill -TERM "$p" 2>/dev/null; done
  sleep 1

  local rows loss
  rows=$(grep -c '' "$OUT/${prefix}_series.csv" 2>/dev/null || echo 0)
  loss="na"
  grep -q "\[LAYER\]" "/tmp/${prefix}_launch.log" 2>/dev/null && \
    loss=$(grep -o "layer.*loss[^,]*" "/tmp/${prefix}_launch.log" | tail -1 | tr ',' ' ')
  log "cell done: $prefix rows=$rows $loss"
  echo "$prefix,$tag,$hs,\"$dlist\",$dur,$seed,$speed,$rows,$loss" >> "$MANIFEST"

  stop_all
  [[ "$rows" -gt 100 ]]
}

main() {
  : > "$MAIN_LOG"
  if [[ "$DRYRUN" != "1" ]]; then
    echo "prefix,tag,hs,domain,duration,seed,speed,rows_series,loss" > "$MANIFEST"
  fi
  local total=0 ok=0 tag hs d1 d2 d3 d4 dur seed clock dlist
  log "R5.11 start plan=$PLAN prefix=$RUN_PREFIX pmax=$P_MAX buf_max=$BUF_MAX"
  while IFS=, read -r tag hs d1 d2 d3 d4 dur seed clock; do
    case "$tag" in ""|\#*|tag) continue ;; esac
    dlist="$d1"
    [[ -n "$d2" ]] && dlist="$dlist,$d2"
    [[ -n "$d3" ]] && dlist="$dlist,$d3"
    [[ -n "$d4" ]] && dlist="$dlist,$d4"
    total=$((total + 1))
    if run_cell "$tag" "$hs" "$dlist" "$dur" "$seed" "$clock"; then
      ok=$((ok + 1))
    fi
    log "progress: $ok/$total OK"
  done < "$PLAN"
  log "R5.11 DONE total=$total ok=$ok manifest=$MANIFEST"
  echo "R511_DONE_OK=$ok TOTAL=$total"
}

main "$@"
