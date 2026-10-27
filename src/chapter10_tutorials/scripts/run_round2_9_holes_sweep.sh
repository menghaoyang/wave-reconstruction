#!/usr/bin/env bash
# =====================================================================
# 第 2.9 轮：稀疏域（9 m，1 点/m²）+ 局部空白注入 A→C 跨机实验
#
# 问题：生成端在拟合域内制造"数据缺失"，比较三种缺失形态对拟合精度的影响

#
# 链路/谱型/安全红线与第 2.7 轮完全一致：
#   A 机（生成端 192.168.2.51, eno1）--网线/UDP--> C 机（重建端 192.168.2.150, enp1s0）
#   A 机独立实例（独立目录/独立 master 11399/独立 UDP 目标）
#   Ochi-Hubble 双峰 λ1=1.5 / λ2=3.0 / τ=2.0 / w2=0.35 / N=10 等能量
#
# 固定条件：
#   生成域 = 拟合域 = 9 × 9 m（x_offset=-4.5）
#   点云密度 1 点/m² ⇒ n_points=81 @10 Hz（每帧逐帧重采样）
#   空白半径 1.5 m = 探针半径（可整盒吞掉一个探针的有效点）
#
# ★★★ 安全红线（与 R2.7 相同，逐字保留）★★★
#   ✗ 禁止 `pkill -f wave_irregular_publisher`（A/B 共用程序名）
#   ✗ 禁止 `pkill -f rosmaster`（会杀 B 的 master 11311）
#   ✓ 只按 launch 文件名 wave_gen_for_c.launch 定位本实例，pkill -P 只杀子进程
# =====================================================================
set -uo pipefail

# ---------- 可配置项 ----------
ROOT=/home/ouc/catkin_ws
TUT="$ROOT/src/chapter10_tutorials"
OUT="$ROOT/wave_eval"
A_SSH="ouc@192.168.2.51"
A_MASTER_PORT=11399
A_LAUNCH='$HOME/wave_gen_for_c/wave_gen_for_c.launch'
A_LOG_DIR=/tmp/wave_gen_for_c

# 每格时序（与 R2.7 相同：滑窗 300 s 是硬成本）
CONVERGE="${CONVERGE:-300}"
MEASURE="${MEASURE:-300}"
TAIL="${TAIL:-40}"
RUN_SEC=$((CONVERGE + MEASURE))
SLOT_SEC=$((RUN_SEC + TAIL))

# 探针（与 R2.7 相同）
PROBE_R="${PROBE_R:-1.5}"
PROBE_NX="${PROBE_NX:-12}"
PROBE_NY="${PROBE_NY:-12}"
LEGACY_ENABLE="${LEGACY_ENABLE:-false}"

# 谱参数（与 R2.6/R2.7 一致）
OCHI_L1="${OCHI_L1:-1.5}"
OCHI_L2="${OCHI_L2:-3.0}"
OCHI_RATIO="${OCHI_RATIO:-2.0}"
OCHI_FRAC2="${OCHI_FRAC2:-0.35}"
N_COMP="${N_COMP:-10}"

# 固定几何：9 m 域、1 点/m²
S_SIZE="${S_SIZE:-9}"
N_PTS="${N_PTS:-81}"

# 矩阵：3 空白模式 × 3 浪向 = 9 格（Hs=4.0）
MODES_STR="${MODES:-m0 m1 m2 m3}"
CONDS_STR="${CONDS_STR:-4.0:5 4.0:45 4.0:90}"

PREFIX_BASE="${PREFIX:-r29_$(date +%Y%m%d_%H%M%S)}"
MANIFEST="$OUT/${PREFIX_BASE}_manifest.csv"

# ---------- 全局状态 ----------
CUR_PREFIX=""
CUR_MODE=""
C_LAUNCH_PID=""
A_STARTED=0
LAST_A_LOG=""
CSV_PIDS=""

cleanup() {
  local rc=$?
  echo
  echo "[cleanup] 停止实验（退出码 $rc）..."
  stop_csv_recorders
  if [ -n "$C_LAUNCH_PID" ]; then
    kill -9 "$C_LAUNCH_PID" 2>/dev/null
  fi
  pkill -9 -f "[w]ave_udp_eval.launch" 2>/dev/null
  pkill -9 -f "[w]ave_pointcloud_udp_receiver" 2>/dev/null
  pkill -9 -f "[w]ave_reconstruction.py" 2>/dev/null
  pkill -9 -f "[w]ave_reconstruction_eval" 2>/dev/null
  pkill -9 -f "[w]ave_reconstruction_csv_logger" 2>/dev/null
  if [ "$A_STARTED" = "1" ]; then
    stop_a_generator
  fi
  sleep 2
  echo "[cleanup] 残留: $(pgrep -cf '[w]ave_reconstruction|[w]ave_pointcloud' || echo 0)"
}

# ---------- A 机控制 ----------
# mode → A 端 launch 额外参数（backface_density=1.0 在 launch 内已全保留，无需传）
a_mode_args() {
  case "$1" in
    m0) echo "" ;;
    m1) echo 'zero_density_holes_enable:=true zero_density_hole_count_range:=[1,1] zero_density_hole_radius_range:=[1.5,1.5] zero_density_hole_refresh_hz:=1.0' ;;
    m2) echo 'wander_hole_enable:=true wander_hole_radius:=1.5 wander_hole_step_m:=0.1' ;;
    m3) echo 'zero_density_holes_enable:=true zero_density_hole_count_range:=[1,1] zero_density_hole_radius_range:=[1.5,1.5] zero_density_hole_refresh_hz:=1.0 wander_hole_enable:=true wander_hole_radius:=1.5 wander_hole_step_m:=0.1' ;;
    *) echo "" ;;
  esac
}

start_a_generator() {
  local hs="$1" dir="$2" mode="$3"
  local xoff extra logf
  xoff="$(python3 -c "print(-($S_SIZE)/2.0)")"
  extra="$(a_mode_args "$mode")"
  logf="${A_LOG_DIR}_${CUR_PREFIX}.log"
  ssh -o ConnectTimeout=10 "$A_SSH" "mkdir -p $A_LOG_DIR" 2>/dev/null
  ssh -o ConnectTimeout=10 "$A_SSH" \
    "nohup bash -lc 'source \$HOME/catkin_ws/devel/setup.bash && \
      ROS_MASTER_URI=http://localhost:${A_MASTER_PORT} \
      roslaunch ${A_LAUNCH} \
        hs:=$hs dir_deg:=$dir S:=$S_SIZE n_points:=$N_PTS x_offset:=$xoff \
        sea_state_schedule:=$hs,$hs sea_state_dir_list:=$dir,$dir \
        sea_state_duration:=2000 transition_duration:=10 \
        ochi_lambda1:=$OCHI_L1 ochi_lambda2:=$OCHI_L2 \
        ochi_frac2:=$OCHI_FRAC2 ochi_tp_ratio:=$OCHI_RATIO \
        n_components:=$N_COMP $extra' > '$logf' 2>&1 &" 2>/dev/null
  A_STARTED=1
  LAST_A_LOG="$logf"
}

stop_a_generator() {
  # ★ 安全红线：只清本实例（launch 文件名锚点 + pkill -P 子进程），绝不动 B
  ssh -o ConnectTimeout=10 "$A_SSH" '
    RPID=$(pgrep -f "wave_gen_for_c\.launch" | head -1)
    if [ -n "$RPID" ]; then
      pkill -9 -P "$RPID" 2>/dev/null
      kill -9 "$RPID" 2>/dev/null
    fi
    sleep 1; true
  ' 2>/dev/null
  A_STARTED=0
}

wait_for_a_generator() {
  local timeout="${1:-60}" n=0
  while [ "$n" -lt "$timeout" ]; do
    if ssh -o ConnectTimeout=8 "$A_SSH" \
        'pgrep -f "wave_gen_for_c\.launch" >/dev/null' 2>/dev/null; then
      return 0
    fi
    sleep 3
    n=$((n + 3))
  done
  return 1
}

check_a_alive() {
  local out
  out=$(ssh -o ConnectTimeout=10 "$A_SSH" \
    'pgrep -fc "wave_gen_for_c\.launch" || echo 0' 2>/dev/null | tail -1)
  if [ "${out:-0}" -ge 1 ]; then
    return 0
  fi
  echo "[$CUR_PREFIX] ✗ A 机生成端未启动！日志尾部："
  ssh -o ConnectTimeout=10 "$A_SSH" "tail -12 $LAST_A_LOG 2>/dev/null" 2>/dev/null | sed 's/^/    /'
  return 1
}

# ---------- C 机启动 ----------
ensure_rosmaster() {
  if ! pgrep -f "[r]osmaster" >/dev/null 2>&1; then
    echo "[init] 启动 C 机 rosmaster..."
    nohup roscore > /tmp/roscore_r29.log 2>&1 &
    sleep 6
  fi
}

start_c_stack() {
  local prefix="$1" x0="$2" x1="$3"
  cd "$TUT" || return 1
  . "$ROOT/devel/setup.bash" 2>/dev/null
  setsid roslaunch chapter10_tutorials wave_udp_eval.launch \
    csv_prefix:="$prefix" \
    x_min:="$x0" x_max:="$x1" y_min:="$x0" y_max:="$x1" \
    zc_probe_radii:="$PROBE_R" \
    probe_grid_nx:="$PROBE_NX" probe_grid_ny:="$PROBE_NY" \
    rviz_enable:=false foxglove_enable:=false \
    hs_apod_enable:="$LEGACY_ENABLE" zc_h13_cal_enable:="$LEGACY_ENABLE" \
    > "/tmp/${prefix}_launch.log" 2>&1 &
  C_LAUNCH_PID=$!
}

start_csv_recorders() {
  local prefix="$1"
  CSV_PIDS=""
  for spec in \
    "probe_dir:/wave/probe_dir" \
    "probe_grid:/wave/probe_grid_params" \
    "grad_dir:/wave/grad_dir" \
    "params_sig:/wave/params_sig" \
    "params_hs_std:/wave/params_hs_std" \
    "params_hs_ts:/wave/params_hs_ts" \
    "params_tp_dual:/wave/params_tp_dual" \
    "grid_stats:/wave/grid_stats" \
    "probe_grid_spectrum:/wave/probe_grid_spectrum" \
    "timing:/wave/reconstruction_timing" \
    "params_gen:/wave/summary_gen" ; do
    local name="${spec%%:*}" topic="${spec#*:}"
    rostopic echo -p "$topic" > "$OUT/${prefix}_${name}.csv" 2>/dev/null &
    CSV_PIDS="$CSV_PIDS $!"
  done
}

stop_csv_recorders() {
  pkill -f "rostopic echo -p /wave" 2>/dev/null || true
  pkill -f "rostopic echo -p /wave/summary_gen" 2>/dev/null || true
  CSV_PIDS=""
}

stop_c_stack() {
  stop_csv_recorders
  if [ -n "$C_LAUNCH_PID" ]; then
    kill -9 "$C_LAUNCH_PID" 2>/dev/null
    C_LAUNCH_PID=""
  fi
  pkill -9 -f "[w]ave_udp_eval.launch" 2>/dev/null
  pkill -9 -f "[w]ave_pointcloud_udp_receiver" 2>/dev/null
  pkill -9 -f "[w]ave_reconstruction.py" 2>/dev/null
  pkill -9 -f "[w]ave_reconstruction_eval" 2>/dev/null
  pkill -9 -f "[w]ave_reconstruction_csv_logger" 2>/dev/null
  sleep 3
}

# ---------- 链路健康检查（真值列出现有限值才算通） ----------
wait_for_cloud() {
  local timeout="${1:-240}" n=0 rows
  while [ "$n" -lt "$timeout" ]; do
    if [ -f "$OUT/${CUR_PREFIX}_series.csv" ]; then
      rows=$(python3 - "$OUT/${CUR_PREFIX}_series.csv" <<'PY' 2>/dev/null || echo 0
import csv, sys
try:
    r = list(csv.DictReader(open(sys.argv[1])))
except Exception:
    print(0); raise SystemExit
n = 0
for x in r:
    v = x.get("gen_hs_m", "")
    if v not in ("", "nan", "NaN"):
        n += 1
print(n)
PY
)
      if [ "${rows:-0}" -ge 3 ]; then
        return 0
      fi
    fi
    sleep 3
    n=$((n + 3))
  done
  return 1
}

# ---------- 主流程 ----------
main() {
  mkdir -p "$OUT"
  echo "================================================================"
  echo " 第 2.9 轮：稀疏域（${S_SIZE} m，1 点/m²）+ 局部空白注入"
  echo "================================================================"
  echo " 前缀基名 : $PREFIX_BASE"
  echo " A 机     : $A_SSH (独立 master :$A_MASTER_PORT)"
  echo " 探针半径 : $PROBE_R m   网格 ${PROBE_NX}×${PROBE_NY}"
  echo " 每格     : 收敛 ${CONVERGE}s + 测量 ${MEASURE}s + 收尾 ${TAIL}s"
  echo " 几何     : ${S_SIZE}×${S_SIZE} m（生成=拟合），${N_PTS} 点/帧（1 点/m²）"
  echo " 模式     : $MODES_STR   （m0 无 / m1 随机1Hz / m2 游走1m/s / m3 双洞，r=1.5 m）"
  echo " 工况     : $CONDS_STR"
  echo

  if ! ssh -o ConnectTimeout=8 "$A_SSH" 'true' 2>/dev/null; then
    echo "[致命] 无法 SSH 到 A 机 $A_SSH" >&2
    return 1
  fi
  echo "A 机连通 ✓"
  ensure_rosmaster

  echo "idx,mode,hs,dir,n_points,prefix,converge_sec,measure_sec" > "$MANIFEST"

  local idx=0 total
  local n_modes n_conds
  n_modes=$(echo "$MODES_STR" | wc -w)
  n_conds=$(echo "$CONDS_STR" | wc -w)
  total=$((n_modes * n_conds))
  echo "计划 $total 格（$n_modes 模式 × $n_conds 浪向）"
  echo

  local mid=0
  for mode in $MODES_STR; do
    mid=$((mid + 1))
    for cond in $CONDS_STR; do
      local hs dir
      hs="${cond%%:*}"
      dir="${cond##*:}"
      idx=$((idx + 1))
      local x0 x1
      x0="$(python3 -c "print(-($S_SIZE)/2.0)")"
      x1="$(python3 -c "print(($S_SIZE)/2.0)")"
      CUR_PREFIX="${PREFIX_BASE}_${mode}_d${dir}"
      CUR_MODE="$mode"

      echo "-------------------------------------------------------------"
      echo "[$idx/$total] $CUR_PREFIX  Hs=$hs  dir=$dir  mode=$mode  n=$N_PTS"
      echo "-------------------------------------------------------------"
      echo "$idx,$mode,$hs,$dir,$N_PTS,$CUR_PREFIX,$CONVERGE,$MEASURE" >> "$MANIFEST"

      # 1) A 机生成实例（按模式注入空白）
      start_a_generator "$hs" "$dir" "$mode"
      echo "[$idx] A 机生成端启动中（log=$LAST_A_LOG）..."
      if wait_for_a_generator 90; then
        echo "[$idx] A 机生成进程确认 ✓"
      else
        echo "[$idx] ✗ A 机生成端未起来，跳过本格"
        stop_a_generator
        continue
      fi
      sleep 10
      if ! check_a_alive; then
        echo "[$idx] ✗ 跳过本格（A 端启动失败）"
        continue
      fi

      # 2) C 机接收 + 重建 + 评估
      start_c_stack "$CUR_PREFIX" "$x0" "$x1"
      echo "[$idx] C 机重建栈已启动（PID $C_LAUNCH_PID）"
      sleep 30
      start_csv_recorders "$CUR_PREFIX"
      echo "[$idx] CSV 记录器已挂载（$(echo $CSV_PIDS | wc -w) 路）"

      # 3) 等链路通
      if wait_for_cloud 240; then
        echo "[$idx] 链路已通（真值已出现），进入测量窗（${RUN_SEC}s）"
      else
        echo "[$idx] ⚠ 240s 未收到有效真值（继续但数据可能无效）"
      fi

      # 4) 测量窗
      sleep "$RUN_SEC"

      # 5) 收尾
      echo "[$idx] 收尾..."
      sleep "$TAIL"
      stop_c_stack
      stop_a_generator
      sleep 5

      local rows=0
      if [ -f "$OUT/${CUR_PREFIX}_series.csv" ]; then
        rows=$(wc -l < "$OUT/${CUR_PREFIX}_series.csv")
      fi
      echo "[$idx] 完成，series.csv 行数=$rows"
    done
  done

  echo
  echo "================================================================"
  echo " 全部 $total 格完成"
  echo "================================================================"
  echo "数据：$OUT/${PREFIX_BASE}_*"
  echo "清单：$MANIFEST"
  return 0
}

# 独立看门狗（安全红线同 R2.7）
WATCHDOG_SEC=$(( $(echo "$MODES_STR" | wc -w) * $(echo "$CONDS_STR" | wc -w) * SLOT_SEC + 900 ))
(
  sleep "$WATCHDOG_SEC"
  echo "[watchdog] 超时 ${WATCHDOG_SEC}s，强制清理" >&2
  pkill -9 -f "[w]ave_reconstruction" 2>/dev/null
  pkill -9 -f "[w]ave_pointcloud_udp" 2>/dev/null
  ssh -o ConnectTimeout=10 "$A_SSH" '
    RPID=$(pgrep -f "wave_gen_for_c\.launch" | head -1)
    if [ -n "$RPID" ]; then
      pkill -9 -P "$RPID" 2>/dev/null
      kill -9 "$RPID" 2>/dev/null
    fi
  ' 2>/dev/null
) &
WATCHDOG_PID=$!

trap cleanup EXIT INT TERM HUP
main
rc=$?
kill "$WATCHDOG_PID" 2>/dev/null
exit $rc
