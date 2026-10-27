#!/usr/bin/env bash
# =====================================================================
# 第 3.11 轮v2：逐帧明细诊断（box_diag 补录）5-Hs 复跑 编排脚本（本机生成版）
#
# 与 R3.3 的差异：
#   - 视场 4×4→2×2（S_SIZE=2，N_PTS=4，GEN_XOFF=-1.0）
#   - 探针 2×2→1 个（圆心 0,0，r=1.5 ≥ 对角 √2，每帧 4 点全部入盒）
#   - 工况 6→5 格：Hs 扫描 h40 h30 h20 h10 h05（COND_HS 逐格化）
#   - 无空洞（空洞响应不适用；dose 轴改 Hs，见后处理）
#   - 浪向：grad_dir 正常（点云结构张量）；probe_dir N/A（单探针无基线）
#   - DRYRUN=1 只打印每格参数串，无任何副作用（不 roscore/pkill/写盘）
#   - 快照白名单 SNAP_CELLS（默认 rn4 mix22）
#   - 遥测：rosparam /wave_generator/{wander_centers_live,random_holes_live}
#
# 安全红线（同 R2.9/2.10）：
#   - pkill 一律带 [w] 首字符防自匹配
#   - 只按 launch 文件名定位本实例
#   - 绝不 pkill -f rosmaster（只清 11399 端口的实例 master）
# =====================================================================
set -uo pipefail

# ---------- 可配置项 ----------
ROOT=/home/ouc/catkin_ws
TUT="$ROOT/src/chapter10_tutorials"
OUT="$ROOT/wave_eval"
GEN_MASTER_PORT=11399
GEN_LAUNCH=wave_gen_local_r210.launch

# 每格时序（与 R2.9/2.10 相同：滑窗 300 s 是硬成本）
CONVERGE="${CONVERGE:-300}"
MEASURE="${MEASURE:-300}"
TAIL="${TAIL:-40}"
RUN_SEC=$((CONVERGE + MEASURE))
SLOT_SEC=$((RUN_SEC + TAIL))

# 格子子集选择（冒烟/续跑用）
CELLS="${CELLS:-h40 h30 h20 h10 h05}"
SNAP_CELLS="${SNAP_CELLS:-hs05 hs20}"
DRYRUN="${DRYRUN:-0}"

# 探针（R2.10 修复后链路口径）
PROBE_R="${PROBE_R:-1.5}"
PROBE_NX="${PROBE_NX:-1}"
PROBE_NY="${PROBE_NY:-1}"
LEGACY_ENABLE="${LEGACY_ENABLE:-false}"

# Ochi 双峰（与 R2.6~2.10 一致）
OCHI_L1=1.5; OCHI_L2=3.0; OCHI_RATIO=2.0; OCHI_FRAC2=0.35; N_COMP=10

# 几何：拟合域 9 m 居中；生成域 x 两端各延伸 10 m；密度 1 点/m²
S_SIZE=2
EXT_X=0
GEN_LX=$((S_SIZE + 2 * EXT_X))          # 2
GEN_XOFF="$(python3 -c "print(-($GEN_LX)/2.0)")"   # -1.0
N_PTS=$((GEN_LX * S_SIZE))              # 4

cell_hs() {  # → 海况真值（Hs 扫描自变量，逐格）
  case "$1" in
    h40) echo "4.0" ;;
    h30) echo "3.0" ;;
    h20) echo "2.0" ;;
    h10) echo "1.0" ;;
    h05) echo "0.5" ;;
    *) echo "4.0" ;;
  esac
}
COND_DIR="45"

PREFIX_BASE="${PREFIX:-r40_$(date +%Y%m%d_%H%M%S)}"
MANIFEST="$OUT/${PREFIX_BASE}_manifest.csv"

# ---------- 全局状态 ----------
CUR_PREFIX=""
CUR_CELL=""
C_LAUNCH_PID=""
G_LAUNCH_PID=""
SNAP_PID=""
G_STARTED=0
CSV_PIDS=""

cleanup() {
  local rc=$?
  echo
  echo "[cleanup] 停止实验（退出码 $rc）..."
  stop_snapshot
  stop_csv_recorders
  [ -n "$C_LAUNCH_PID" ] && kill -9 "$C_LAUNCH_PID" 2>/dev/null
  [ -n "$G_LAUNCH_PID" ] && kill -9 "$G_LAUNCH_PID" 2>/dev/null
  pkill -9 -f "[w]ave_udp_eval.launch" 2>/dev/null
  pkill -9 -f "[w]ave_pointcloud_udp_receiver" 2>/dev/null
  pkill -9 -f "[w]ave_reconstruction.py" 2>/dev/null
  pkill -9 -f "[w]ave_reconstruction_eval" 2>/dev/null
  pkill -9 -f "[w]ave_reconstruction_csv_logger" 2>/dev/null
  if [ "$G_STARTED" = "1" ]; then
    stop_generator
  fi
  # 只清本实例的 11399 master（绝不碰默认 master）
  pkill -9 -f "[r]osmaster --core -p $GEN_MASTER_PORT" 2>/dev/null
  pkill -9 -f "[r]oscore -p $GEN_MASTER_PORT" 2>/dev/null
  sleep 2
  echo "[cleanup] 残留: $(pgrep -cf '[w]ave_reconstruction|[w]ave_pointcloud|[w]ave_irregular_publisher_portable' || echo 0)"
}

# ---------- 空白数量格映射（R3.1 核心） ----------
cell_args() {
  case "$1" in
    m0)
      echo "" ;;
    rn*)
      local n="${1#rn}"
      echo "zero_density_holes_enable:=true zero_density_hole_count_range:=[${n},${n}] zero_density_hole_radius_range:=[1.0,1.0] zero_density_hole_refresh_hz:=1.0" ;;
    wm*)
      local m="${1#wm}"
      echo "wander_hole_enable:=true wander_hole_radius:=1.0 wander_hole_step_m:=0.1 wander_hole_count:=${m}" ;;
    mix*)
      local nm="${1#mix}"
      local n="${nm:0:1}"
      local m="${nm:1:1}"
      echo "zero_density_holes_enable:=true zero_density_hole_count_range:=[${n},${n}] zero_density_hole_radius_range:=[1.0,1.0] zero_density_hole_refresh_hz:=1.0 wander_hole_enable:=true wander_hole_radius:=1.0 wander_hole_step_m:=0.1 wander_hole_count:=${m}" ;;
    *) echo "" ;;
  esac
}

cell_nm() {  # → "n_random n_wander"
  case "$1" in
    m0) echo "0 0" ;;
    rn*) echo "${1#rn} 0" ;;
    wm*) echo "0 ${1#wm}" ;;
    mix*) local nm="${1#mix}"; echo "${nm:0:1} ${nm:1:1}" ;;
    *) echo "0 0" ;;
  esac
}

nominal_left() {  # 名义剩余点 = 16 - 3.14*(N+M)（仅记录，不作分析轴）
  python3 -c "print(round(16 - 3.14 * ($1 + $2)))"
}

# ---------- 本机生成端（独立 master :11399） ----------
start_generator() {
  local hs="$1" dir="$2" cell="$3" extra
  extra="$(cell_args "$cell")"
  cd "$TUT" || return 1
  . "$ROOT/devel/setup.bash" 2>/dev/null
  # shellcheck disable=SC2086
  ROS_MASTER_URI="http://localhost:${GEN_MASTER_PORT}" \
    setsid roslaunch chapter10_tutorials "$GEN_LAUNCH" \
      hs:="$hs" dir_deg:="$dir" \
      gen_length_x:="$GEN_LX" x_offset:="$GEN_XOFF" width_y:="$S_SIZE" \
      n_points:="$N_PTS" \
      ochi_lambda1:="$OCHI_L1" ochi_lambda2:="$OCHI_L2" \
      ochi_tp_ratio:="$OCHI_RATIO" ochi_frac2:="$OCHI_FRAC2" \
      n_components:="$N_COMP" \
      holes_x_min:="-1.0" holes_x_max:="1.0" \
      $extra > "/tmp/${CUR_PREFIX}_gen.log" 2>&1 &
  G_LAUNCH_PID=$!
  G_STARTED=1
}

stop_generator() {
  local rpid
  rpid=$(pgrep -f "[w]ave_gen_local_r210\.launch" | head -1)
  if [ -n "$rpid" ]; then
    pkill -9 -P "$rpid" 2>/dev/null
    kill -9 "$rpid" 2>/dev/null
  fi
  pkill -9 -f "[w]ave_irregular_publisher_r210" 2>/dev/null
  G_STARTED=0
}

wait_for_generator() {
  local timeout="${1:-60}" n=0
  while [ "$n" -lt "$timeout" ]; do
    if pgrep -f "[w]ave_gen_local_r210\.launch" >/dev/null 2>&1; then
      return 0
    fi
    sleep 2
    n=$((n + 2))
  done
  return 1
}

check_generator_alive() {
  pgrep -f "[w]ave_gen_local_r210\.launch" >/dev/null 2>&1
}

# ---------- C 机重建栈（默认 master，c9 口径固定 9m 拟合窗） ----------
ensure_rosmaster() {
  if ! pgrep -f "[r]osmaster --core" >/dev/null 2>&1; then
    echo "[init] 启动 C 机默认 rosmaster..."
    nohup roscore > /tmp/roscore_r31.log 2>&1 &
    sleep 6
  fi
}

start_c_stack() {
  local prefix="$1"
  cd "$TUT" || return 1
  . "$ROOT/devel/setup.bash" 2>/dev/null
  # R3.4：点饥饿极限——点数门降至 1/1（用户指令；默认 30/15 会把 4 点帧全拒）
  rosparam set /livox_wave_processor/min_points 1
  rosparam set /livox_wave_processor/min_points_soft 1
  # R3.4：潮位点门 50→1（直接改 wave_reconstruction.launch）+ 空间 SIG 探针点门 6→1
  # 多帧积累已从代码删除（每帧直接处理；潮位/梯度/空间SIG 本就时间窗累积）
  rosparam set /livox_wave_processor/tide_min_points 1
  # R3.6：lse_spectrum 谱窗 120→300 s（用户指令：长窗降低 df、提高 Hm0/Tp 谱分辨率）
  rosparam set /livox_wave_processor/lse_spec_window_sec 300.0
  # R3.7：自适应双带边界 + 分带值发布（spec 2026-10-23-round37-adaptive-band）
  rosparam set /livox_wave_processor/lse_spec_band_adaptive true
  rosparam set /livox_wave_processor/lse_spec_tp_ratio 2.0
  rosparam set /livox_wave_processor/lse_spec_band_halfwidth 1.35
  rosparam set /livox_wave_processor/sig_probe_min_points 1
  setsid roslaunch chapter10_tutorials wave_udp_eval.launch \
    csv_prefix:="$prefix" \
    x_min:="-3.0" x_max:="3.0" y_min:="-3.0" y_max:="3.0" \
    zc_probe_radii:="$PROBE_R" \
    zc_probe_centers:="0.0,0.0" \
    probe_grid_nx:="$PROBE_NX" probe_grid_ny:="$PROBE_NY" \
    rviz_enable:=false foxglove_enable:=false \
    hs_apod_enable:="$LEGACY_ENABLE" zc_h13_cal_enable:="$LEGACY_ENABLE" \
    temporal_enable:=false ror_enable:=false sor_enable:=false mcf_enable:=false \
    > "/tmp/${prefix}_launch.log" 2>&1 &
  C_LAUNCH_PID=$!
  # R3.7：轮首预热 90 s（4σ 参考链路建立，避免 h40/h30 的 k/4σ 口径缺失）
  echo "  预热 90 s（4σ 参考建立）..."
  sleep 90
}

start_csv_recorders() {
  local prefix="$1"
  CSV_PIDS=""
  local spec name topic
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
    "dir_lse:/wave/dir_lse" \
    "lse_spectrum:/wave/lse_spectrum" \
    "lse_calib:/wave/lse_spec_calib" \
    "spec_norm:/wave/probe_grid_spec_norm" \
    "box_diag:/wave/probe_box_diag" \
    "params_gen:/wave/summary_gen" ; do
    name="${spec%%:*}"; topic="${spec#*:}"
    rostopic echo -p "$topic" > "$OUT/${prefix}_${name}.csv" 2>/dev/null &
    CSV_PIDS="$CSV_PIDS $!"
  done
}

stop_csv_recorders() {
  pkill -f "rostopic echo -p /wave" 2>/dev/null || true
  CSV_PIDS=""
}

# ---------- 点云快照（SNAP_CELLS 白名单） ----------
start_snapshot() {
  local prefix="$1"
  SNAP_PID=""
  case " $SNAP_CELLS " in
    *" $CUR_CELL "*) ;;
    *) return 0 ;;
  esac
  nohup python3 -u "$TUT/scripts/snapshot_cloud_r210.py" \
    --out "$OUT/${prefix}_snaps" --period 10 --max 45 \
    > "/tmp/${prefix}_snap.log" 2>&1 &
  SNAP_PID=$!
}

stop_snapshot() {
  if [ -n "$SNAP_PID" ]; then
    kill -9 "$SNAP_PID" 2>/dev/null
    SNAP_PID=""
  fi
  pkill -f "[s]napshot_cloud_r210" 2>/dev/null || true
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

  # DRYRUN：只打印每格参数串，零副作用（不 roscore/pkill/写盘）
  if [ "$DRYRUN" = "1" ]; then
    local cell
    for cell in $CELLS; do
      echo "[dryrun] $cell :: $(cell_args "$cell")"
    done
    return 0
  fi

  echo "================================================================"
  echo " 第 3.11 轮v2：逐帧明细诊断（box_diag 补录）5-Hs 复跑（圆盒探针 r=1.5m，无 kdtree）"
  echo "================================================================"
  echo " 前缀基名 : $PREFIX_BASE"
  echo " 生成端   : 本机 $GEN_LAUNCH（独立 master :$GEN_MASTER_PORT，UDP 回环）"
  echo " 探针     : grid 圆盒 r=1.0m × 单探针布局（圆心 0,0，r=1.5 铺满 2×2，无 kdtree）"
  echo " 每格     : 收敛 ${CONVERGE}s + 测量 ${MEASURE}s + 收尾 ${TAIL}s"
  echo " 口径     : Hs=逐格 4/3/2/1/0.5 m，dir=${COND_DIR}°，$N_PTS 点/帧，r=1.5 m 单探针（无空洞）"
  echo " 矩阵     : ${CELLS}"
  echo

  if ss -ltn 2>/dev/null | grep -q ":$GEN_MASTER_PORT "; then
    echo "[提示] 端口 $GEN_MASTER_PORT 已被占用（可能残留实例 master），先清理"
    pkill -9 -f "[r]osmaster --core -p $GEN_MASTER_PORT" 2>/dev/null
    sleep 1
  fi
  ensure_rosmaster

  echo "idx,cell,n_random,n_wander,nominal_left,hs,dir,prefix,converge_sec,measure_sec" > "$MANIFEST"

  local idx=0
  local total
  total=$(echo $CELLS | wc -w)
  local cell n_r n_m nl
  echo "计划 $total 格"
  echo

  for cell in $CELLS; do
    read -r n_r n_m <<< "$(cell_nm "$cell")"
    nl="$(nominal_left "$n_r" "$n_m")"
    idx=$((idx + 1))
    CUR_PREFIX="${PREFIX_BASE}_${cell}"
    COND_HS="$(cell_hs "$cell")"
    CUR_CELL="$cell"

    echo "-------------------------------------------------------------"
    echo "[$idx/$total] $CUR_PREFIX  Hs=$COND_HS dir=$COND_DIR  N_随机=$n_r M_游走=$n_m 名义剩=$nl"
    echo "-------------------------------------------------------------"
    echo "$idx,$cell,$n_r,$n_m,$nl,$COND_HS,$COND_DIR,$CUR_PREFIX,$CONVERGE,$MEASURE" >> "$MANIFEST"

    # 1) 本机生成实例（按格注入空白；独立 master 自动拉起）
    start_generator "$COND_HS" "$COND_DIR" "$cell"
    echo "[$idx] 生成端启动中（log=/tmp/${CUR_PREFIX}_gen.log）..."
    if wait_for_generator 60; then
      echo "[$idx] 生成进程确认 ✓"
    else
      echo "[$idx] ✗ 生成端未起来，跳过本格"
      stop_generator
      continue
    fi
    sleep 8
    if ! check_generator_alive; then
      echo "[$idx] ✗ 跳过本格（生成端启动失败）"
      echo "----- 生成端日志尾部 -----"
      tail -12 "/tmp/${CUR_PREFIX}_gen.log" 2>/dev/null
      continue
    fi

    # 2) C 机接收 + 重建 + 评估（9m 拟合窗）
    start_c_stack "$CUR_PREFIX"
    echo "[$idx] 重建栈已启动（PID $C_LAUNCH_PID）"
    sleep 30
    start_csv_recorders "$CUR_PREFIX"
    echo "[$idx] CSV 记录器已挂载（$(echo $CSV_PIDS | wc -w) 路）"

    # 3) 等链路通
    if wait_for_cloud 240; then
      echo "[$idx] 链路已通（真值已出现），进入测量窗（${RUN_SEC}s）"
    else
      echo "[$idx] ⚠ 240s 未收到有效真值（继续但数据可能无效）"
    fi

    # 3.5) 点云快照（SNAP_CELLS 白名单格）
    start_snapshot "$CUR_PREFIX"

    # 4) 测量窗
    sleep "$RUN_SEC"

    # 5) 收尾
    echo "[$idx] 收尾..."
    sleep "$TAIL"
    stop_snapshot
    stop_c_stack
    stop_generator
    sleep 5

    local rows=0
    if [ -f "$OUT/${CUR_PREFIX}_series.csv" ]; then
      rows=$(wc -l < "$OUT/${CUR_PREFIX}_series.csv")
    fi
    echo "[$idx] 完成，series.csv 行数=$rows"
  done

  echo
  echo "================================================================"
  echo " 全部 $total 格完成"
  echo "================================================================"
  echo "数据：$OUT/${PREFIX_BASE}_*"
  echo "清单：$MANIFEST"
  return 0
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

N_CELLS=$(echo $CELLS | wc -w)
WATCHDOG_SEC=$(( N_CELLS * SLOT_SEC + 900 ))
if [ "$DRYRUN" != "1" ]; then
(
  sleep "$WATCHDOG_SEC"
  echo "[watchdog] 超时 ${WATCHDOG_SEC}s，强制清理" >&2
  pkill -9 -f "[w]ave_reconstruction" 2>/dev/null
  pkill -9 -f "[w]ave_pointcloud_udp" 2>/dev/null
  pkill -9 -f "[w]ave_gen_local_r210" 2>/dev/null
  pkill -9 -f "[r]osmaster --core -p $GEN_MASTER_PORT" 2>/dev/null
) &
WATCHDOG_PID=$!
trap cleanup EXIT INT TERM HUP
fi

main
rc=$?
if [ "$DRYRUN" != "1" ]; then
  kill "$WATCHDOG_PID" 2>/dev/null
fi
exit $rc
