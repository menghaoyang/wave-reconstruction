#!/usr/bin/env bash
# =====================================================================
# 第 2.10 轮：延伸场（29×9 m）+ 空白注入 编排脚本（本机生成版）
#
# 与 R2.9 的差异：
#   - 生成端在本机（C 机）wave_gen_local_r210.launch，独立 master :11399
#     （A 机 wave_irregular_publisher.py 已于 10-19 被第三方改名/升级，
#      按 A/B 独立性红线不碰 A 机，本机 UDP 回环替代 A→C 链路）
#   - 生成域 29×9 m（拟合域 9×9 m 居中，x 两端各延伸 10 m），261 点/帧 @10Hz
#   - 空白中心约束在中央 9×9 m（holes_x_min/max）
#   - 主臂 c9（裁剪 [-4.5,4.5]²）+ 探索臂 c29（不裁剪，d45 only）
#   - d45 各格记录 /livox/lidar 快照（点云对比图素材）
#
# 安全红线（同 R2.9）：
#   - pkill 一律带 [w] 首字符防自匹配
#   - 只按 launch 文件名 wave_gen_local_r210.launch 定位本实例
#   - 绝不 pkill -f rosmaster（只清 11399 端口的实例 master）
# =====================================================================
set -uo pipefail

# ---------- 可配置项 ----------
ROOT=/home/ouc/catkin_ws
TUT="$ROOT/src/chapter10_tutorials"
OUT="$ROOT/wave_eval"
GEN_MASTER_PORT=11399
GEN_LAUNCH=wave_gen_local_r210.launch

# 每格时序（与 R2.9 相同：滑窗 300 s 是硬成本）
CONVERGE="${CONVERGE:-300}"
MEASURE="${MEASURE:-300}"
TAIL="${TAIL:-40}"
RUN_SEC=$((CONVERGE + MEASURE))
SLOT_SEC=$((RUN_SEC + TAIL))

# 探针（与 R2.9 相同）
PROBE_R="${PROBE_R:-1.5}"
PROBE_NX="${PROBE_NX:-3}"
PROBE_NY="${PROBE_NY:-3}"
LEGACY_ENABLE="${LEGACY_ENABLE:-false}"

# Ochi 双峰（与 R2.6~2.9 一致）
OCHI_L1=1.5; OCHI_L2=3.0; OCHI_RATIO=2.0; OCHI_FRAC2=0.35; N_COMP=10

# 几何：拟合域 9 m 居中；生成域 x 两端各延伸 EXT_X=10 m；密度 1 点/m²
S_SIZE=9
EXT_X=10
GEN_LX=$((S_SIZE + 2 * EXT_X))          # 29
GEN_XOFF="$(python3 -c "print(-($GEN_LX)/2.0)")"   # -14.5
N_PTS=$((GEN_LX * S_SIZE))              # 261

# 矩阵：主臂 c9 = m0/m1/m2 × 3 浪向；探索臂 c29 = m0/m1/m2 × 45°
MODES_STR="${MODES:-m0 m1 m2}"
CONDS_STR="${CONDS_STR:-4.0:5 4.0:45 4.0:90}"
C29_CONDS_STR="${C29_CONDS_STR:-4.0:45}"
SNAP_DIR_FLAG="${SNAP_DIR:-45}"          # 哪个浪向记快照

PREFIX_BASE="${PREFIX:-r210_$(date +%Y%m%d_%H%M%S)}"
MANIFEST="$OUT/${PREFIX_BASE}_manifest.csv"

# ---------- 全局状态 ----------
CUR_PREFIX=""
CUR_MODE=""
CUR_ARM="c9"
C_LAUNCH_PID=""
G_LAUNCH_PID=""
SNAP_PID=""
G_STARTED=0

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

# ---------- 空白模式参数（R2.9 同参） ----------
mode_args() {
  case "$1" in
    m1) echo 'zero_density_holes_enable:=true zero_density_hole_count_range:=[1,1] zero_density_hole_radius_range:=[1.5,1.5] zero_density_hole_refresh_hz:=1.0' ;;
    m2) echo 'wander_hole_enable:=true wander_hole_radius:=1.5 wander_hole_step_m:=0.1' ;;
    *) echo "" ;;
  esac
}

# ---------- 本机生成端（独立 master :11399） ----------
start_generator() {
  local hs="$1" dir="$2" mode="$3" extra
  extra="$(mode_args "$mode")"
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
      holes_x_min:="-4.5" holes_x_max:="4.5" \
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

# ---------- C 机重建栈（默认 master） ----------
ensure_rosmaster() {
  if ! pgrep -f "[r]osmaster --core" >/dev/null 2>&1; then
    echo "[init] 启动 C 机默认 rosmaster..."
    nohup roscore > /tmp/roscore_r210.log 2>&1 &
    sleep 6
  fi
}

start_c_stack() {
  local prefix="$1" x0="$2" x1="$3"
  cd "$TUT" || return 1
  . "$ROOT/devel/setup.bash" 2>/dev/null
  setsid roslaunch chapter10_tutorials wave_udp_eval.launch \
    csv_prefix:="$prefix" \
    x_min:="$x0" x_max:="$x1" y_min:="-4.5" y_max:="4.5" \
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

# ---------- 点云快照（点云对比素材） ----------
start_snapshot() {
  local prefix="$1"
  SNAP_PID=""
  if [ "$CUR_ARM" != "c9" ]; then return 0; fi
  if ! python3 -c "import sys; sys.exit(0 if abs(float('${CUR_SNAP_DIR:-0}') - 45.0) < 1e-6 else 1)" 2>/dev/null; then
    return 0
  fi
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
  echo "================================================================"
  echo " 第 2.10 轮：延伸场（${GEN_LX}×${S_SIZE} m，1 点/m²）+ 空白注入（本机生成）"
  echo "================================================================"
  echo " 前缀基名 : $PREFIX_BASE"
  echo " 生成端   : 本机 $GEN_LAUNCH（独立 master :$GEN_MASTER_PORT，UDP 回环）"
  echo " 探针半径 : $PROBE_R m   网格 ${PROBE_NX}×${PROBE_NY}（12×12 只铺拟合域）"
  echo " 每格     : 收敛 ${CONVERGE}s + 测量 ${MEASURE}s + 收尾 ${TAIL}s"
  echo " 几何     : 生成 ${GEN_LX}×${S_SIZE} m（x∈[$GEN_XOFF,$(python3 -c "print($GEN_XOFF+$GEN_LX)")])，拟合 9×9 m 居中，$N_PTS 点/帧"
  echo " 空白     : r=1.5 m，中心约束 x∈[-4.5,4.5]；m0 无 / m1 随机1Hz / m2 游走1m/s"
  echo " 矩阵     : c9 主臂 ${MODES_STR} × ${CONDS_STR}；c29 探索臂 ${MODES_STR} × ${C29_CONDS_STR}"
  echo

  if ss -ltn 2>/dev/null | grep -q ":$GEN_MASTER_PORT "; then
    echo "[提示] 端口 $GEN_MASTER_PORT 已被占用（可能残留实例 master），先清理"
    pkill -9 -f "[r]osmaster --core -p $GEN_MASTER_PORT" 2>/dev/null
    sleep 1
  fi
  ensure_rosmaster

  echo "idx,arm,mode,hs,dir,n_points,prefix,converge_sec,measure_sec" > "$MANIFEST"

  local idx=0
  local arm cond mode hs dir x0 x1
  # 总格数 = c9 格数 + c29 格数（C29_CONDS_STR=none 可关闭探索臂）
  local total
  total=$(( N_C9 + N_C29 ))
  echo "计划 $total 格"
  echo

  for arm in c9 c29; do
    local conds
    if [ "$arm" = "c9" ]; then
      conds="$CONDS_STR"
    else
      # 支持 C29_CONDS_STR=none 关闭探索臂
      case "$C29_CONDS_STR" in
        none|NONE|0|off) conds="" ;;
        *) conds="${C29_CONDS_STR:-4.0:45}" ;;
      esac
    fi
    for mode in $MODES_STR; do
      for cond in $conds; do
        hs="${cond%%:*}"
        dir="${cond##*:}"
        idx=$((idx + 1))
        if [ "$arm" = "c9" ]; then
          x0="$(python3 -c "print(-($S_SIZE)/2.0)")"; x1="$(python3 -c "print(($S_SIZE)/2.0)")"
        else
          x0="$GEN_XOFF"; x1="$(python3 -c "print($GEN_XOFF+$GEN_LX)")"
        fi
        CUR_PREFIX="${PREFIX_BASE}_${mode}_d${dir}_${arm}"
        CUR_MODE="$mode"; CUR_ARM="$arm"; CUR_SNAP_DIR="$dir"

        echo "-------------------------------------------------------------"
        echo "[$idx/$total] $CUR_PREFIX  Hs=$hs  dir=$dir  mode=$mode  arm=$arm  n=$N_PTS  clip=[$x0,$x1]"
        echo "-------------------------------------------------------------"
        echo "$idx,$arm,$mode,$hs,$dir,$N_PTS,$CUR_PREFIX,$CONVERGE,$MEASURE" >> "$MANIFEST"

        # 1) 本机生成实例（按模式注入空白；独立 master 自动拉起）
        start_generator "$hs" "$dir" "$mode"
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

        # 2) C 机接收 + 重建 + 评估
        start_c_stack "$CUR_PREFIX" "$x0" "$x1"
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

        # 3.5) 点云快照（d45 的 c9 格）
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

# 独立看门狗
c29_cell_count() {
  case "$C29_CONDS_STR" in
    none|NONE|0|off) echo 0 ;;
    *) echo "$(( $(echo "$MODES_STR" | wc -w) * $(echo "${C29_CONDS_STR:-4.0:45}" | wc -w) ))" ;;
  esac
}
N_C9=$(( $(echo "$MODES_STR" | wc -w) * $(echo "$CONDS_STR" | wc -w) ))
N_C29=$(c29_cell_count)
WATCHDOG_SEC=$(( (N_C9 + N_C29) * SLOT_SEC + 900 ))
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
main
rc=$?
kill "$WATCHDOG_PID" 2>/dev/null
exit $rc
