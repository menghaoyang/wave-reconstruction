#!/usr/bin/env bash
# =====================================================================
# 第 5.3 轮：集合谱能量口径改造在线验证（长峰，5 工况）
#
# 目的：验证 wave_reconstruction_method_probe_grid._probe_spectrum 的
#       level_mode="variance"（能量由跨探针方差中位数锚定）相对旧
#       level_mode="spectral"（谱积分）在线表现。**单趟实验同时产出两种
#       口径**：/wave/probe_spec_diag 里 Hm0（variance）与 Hm0_spec_raw
#       （spectral）同源同帧，可直接 A/B，无需跑两遍。
#
# 与 R3.8 的差异：
#   - 超参数全部指向 11398（重建）/11399（生成），**不碰 11311**
#   - UDP 5020/5021（避开并行工作空间 catkin_ws_sp 的 5000/5001 与 5010/5011）
#   - 5 工况 h40 h30 h20 h10 h05，dir=45°，长峰（gen launch 无方向扩展）
#   - 新增记录 /wave/probe_spec_diag（Hm0 / Hm0_spec_raw / capture_ratio /
#     n_periodogram / n_probes_spec / seg_sec）
#
# ★ 并行安全红线（catkin_ws_sp 可能正在跑实验）：
#   本脚本**绝不使用全局 pkill**。所有清理都走 kill_tree($PID) 递归杀自己
#   启动的进程树。原因：全局 `pkill -f "[w]ave_reconstruction.py"` 会连带
#   杀死另一工作空间正在运行的节点。
#
# 用法：
#   DRYRUN=1 bash run_round5_3_spec_level.sh           # 只打印参数，零副作用
#   bash run_round5_3_spec_level.sh                    # 正式跑（约 70 min）
#   CELLS="h40" bash run_round5_3_spec_level.sh        # 单格冒烟
# =====================================================================
set -uo pipefail

# ---------- 可配置项 ----------
ROOT=/home/ouc/catkin_ws
TUT="$ROOT/src/chapter10_tutorials"
OUT="$ROOT/wave_eval"

# ★ 隔离端口（catkin_ws_sp 用 11411 + 5000/5001 + 5010/5011）
GEN_MASTER_PORT="${GEN_MASTER_PORT:-11399}"
REC_MASTER_PORT="${REC_MASTER_PORT:-11398}"
UDP_CLOUD_PORT="${UDP_CLOUD_PORT:-5020}"
UDP_PARAMS_PORT="${UDP_PARAMS_PORT:-5021}"
GEN_LAUNCH=wave_gen_local_r210.launch
GEN_URI="http://localhost:${GEN_MASTER_PORT}"
REC_URI="http://localhost:${REC_MASTER_PORT}"

# 每格时序
CONVERGE="${CONVERGE:-300}"
MEASURE="${MEASURE:-300}"
TAIL="${TAIL:-40}"
RUN_SEC=$((CONVERGE + MEASURE))
SLOT_SEC=$((RUN_SEC + TAIL + 130))

CELLS="${CELLS:-h40 h30 h20 h10 h05}"
DRYRUN="${DRYRUN:-0}"
SPEC_LEVEL_MODE="${SPEC_LEVEL_MODE:-variance}"

# 探针（与 R3.8 主数据同口径）
PROBE_R="${PROBE_R:-1.5}"
PROBE_NX="${PROBE_NX:-1}"
PROBE_NY="${PROBE_NY:-1}"
LEGACY_ENABLE="${LEGACY_ENABLE:-false}"

# Ochi 双峰（与 R2.6~R3.8 一致）；长峰 = gen launch 无 dir_spread
OCHI_L1=1.5; OCHI_L2=3.0; OCHI_RATIO=2.0; OCHI_FRAC2=0.35; N_COMP=10

# 几何：2×2 拟合域、4 点/帧（与 R3.7/R3.8 主表一致）
S_SIZE=2
EXT_X=0
GEN_LX=$((S_SIZE + 2 * EXT_X))
GEN_XOFF="$(python3 -c "print(-($GEN_LX)/2.0)")"
N_PTS=$((GEN_LX * S_SIZE))
COND_DIR="45"

PREFIX_BASE="${PREFIX:-r53_$(date +%Y%m%d_%H%M%S)}"
MANIFEST="$OUT/${PREFIX_BASE}_manifest.csv"

# ---------- 全局状态 ----------
CUR_PREFIX=""
CUR_CELL=""
GEN_PID=""
REC_PID=""
MASTER_PID=""
CSV_PIDS=""
STARTED_MASTER=0
STARTED_GEN=0
STARTED_REC=0

# ---------- 只杀自己的进程树（绝不全局 pkill） ----------
kill_tree() {
  local pid="${1:-}"
  [ -z "$pid" ] && return 0
  kill -0 "$pid" 2>/dev/null || return 0
  local kids k
  kids=$(pgrep -P "$pid" 2>/dev/null || true)
  for k in $kids; do kill_tree "$k"; done
  kill -9 "$pid" 2>/dev/null || true
}

# ---------- 端口占用预检（只清"自己端口"上的残留，绝不碰他人） ----------
reap_own_leftovers() {
  # 只处理两种可精确归属的残留：①本脚本专用 master 端口上的 rosmaster；
  # ②ROS_MASTER_URI 指向本脚本 master 的 UDP 接收端。
  local p mp
  for p in $(pgrep -f "[r]osmaster --core -p ${REC_MASTER_PORT}\b" 2>/dev/null); do
    echo "  [reap] 残留 rosmaster(:$REC_MASTER_PORT) pid=$p"; kill -9 "$p" 2>/dev/null
  done
  for p in $(pgrep -f "[r]osmaster --core -p ${GEN_MASTER_PORT}\b" 2>/dev/null); do
    echo "  [reap] 残留 rosmaster(:$GEN_MASTER_PORT) pid=$p"; kill -9 "$p" 2>/dev/null
  done
  for p in $(pgrep -f "[w]ave_pointcloud_udp_receiver" 2>/dev/null); do
    mp=$(tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -c "ROS_MASTER_URI=http://localhost:${REC_MASTER_PORT}")
    if [ "${mp:-0}" = "1" ]; then
      echo "  [reap] 残留接收端(master:$REC_MASTER_PORT) pid=$p"; kill -9 "$p" 2>/dev/null
    fi
  done
  sleep 2
}

check_ports_free() {
  local p bad=0
  for p in "$REC_MASTER_PORT" "$GEN_MASTER_PORT"; do
    if ss -ltn 2>/dev/null | grep -q ":$p "; then
      echo "  ✗ TCP $p 已被占用"; bad=1
    fi
  done
  for p in "$UDP_CLOUD_PORT" "$UDP_PARAMS_PORT"; do
    if ss -lun 2>/dev/null | grep -q ":$p "; then
      echo "  ✗ UDP $p 已被占用"; bad=1
    fi
  done
  [ "$bad" = "1" ] && return 1
  echo "  ✓ TCP $REC_MASTER_PORT/$GEN_MASTER_PORT 与 UDP $UDP_CLOUD_PORT/$UDP_PARAMS_PORT 均空闲"
  return 0
}

cell_hs() {
  case "$1" in
    h40) echo "4.0" ;; h30) echo "3.0" ;; h20) echo "2.0" ;;
    h10) echo "1.0" ;; h05) echo "0.5" ;; *) echo "4.0" ;;
  esac
}

# ---------- 重建端独立 master ----------
start_rec_master() {
  ROS_MASTER_URI="$REC_URI" setsid roscore -p "$REC_MASTER_PORT" \
    > "/tmp/${PREFIX_BASE}_roscore.log" 2>&1 &
  MASTER_PID=$!
  STARTED_MASTER=1
  local n=0
  while [ "$n" -lt 40 ]; do
    if ss -ltn 2>/dev/null | grep -q ":$REC_MASTER_PORT "; then
      echo "  重建端 master 就绪（:$REC_MASTER_PORT）"
      return 0
    fi
    sleep 1; n=$((n + 1))
  done
  echo "  ✗ master :$REC_MASTER_PORT 未起来"
  return 1
}

# ---------- 本机生成端（独立 master + 独立 UDP 端口） ----------
start_generator() {
  local hs="$1" dir="$2"
  cd "$TUT" || return 1
  ROS_MASTER_URI="$GEN_URI" setsid roslaunch chapter10_tutorials "$GEN_LAUNCH" \
    hs:="$hs" dir_deg:="$dir" \
    gen_length_x:="$GEN_LX" x_offset:="$GEN_XOFF" width_y:="$S_SIZE" \
    n_points:="$N_PTS" \
    ochi_lambda1:="$OCHI_L1" ochi_lambda2:="$OCHI_L2" \
    ochi_tp_ratio:="$OCHI_RATIO" ochi_frac2:="$OCHI_FRAC2" \
    n_components:="$N_COMP" \
    udp_ip:=127.0.0.1 udp_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    > "/tmp/${CUR_PREFIX}_gen.log" 2>&1 &
  GEN_PID=$!
  STARTED_GEN=1
}

# ---------- 重建栈（11398 master） ----------
start_rec_stack() {
  local prefix="$1"
  cd "$TUT" || return 1
  for kv in \
    "min_points 1" "min_points_soft 1" "tide_min_points 1" \
    "sig_probe_min_points 1" \
    "probe_grid_spec_level_mode $SPEC_LEVEL_MODE" \
    "probe_grid_spec_window hann" "probe_grid_spec_tapers 1" \
    "lse_spec_enable false" "dir_lse_enable false"; do
    ROS_MASTER_URI="$REC_URI" rosparam set "/livox_wave_processor/${kv% *}" "${kv#* }" 2>/dev/null || true
  done
  # ★ R5.3 教训：lse_spectrum(0.8–2.6 s/次) + dir_lse(3.0 s/次) 叠加会把整条
  #   计算链拖到 ~0.08 Hz（实测 probe_grid 发布间隔 12.7 s），低于 Hs=4 m 的
  #   Nyquist(0.049 Hz)，数据完全无效。本轮只验证集合谱能量口径，故关闭这两个
  #   不相干的模块；需要它们时再单独开轮。
  ROS_MASTER_URI="$REC_URI" setsid roslaunch chapter10_tutorials wave_udp_eval.launch \
    csv_prefix:="$prefix" \
    udp_cloud_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    x_min:="-3.0" x_max:="3.0" y_min:="-3.0" y_max:="3.0" \
    zc_probe_radii:="$PROBE_R" \
    probe_grid_nx:="$PROBE_NX" probe_grid_ny:="$PROBE_NY" \
    rviz_enable:=false foxglove_enable:=false \
    hs_apod_enable:="$LEGACY_ENABLE" zc_h13_cal_enable:="$LEGACY_ENABLE" \
    > "/tmp/${prefix}_launch.log" 2>&1 &
  REC_PID=$!
  STARTED_REC=1
  echo "  预热 90 s（4σ 参考链路建立）..."
  sleep 90
}

start_csv_recorders() {
  local prefix="$1"
  CSV_PIDS=""
  local spec name topic
  for spec in \
    "probe_grid:/wave/probe_grid_params" \
    "probe_spec_diag:/wave/probe_spec_diag" \
    "params_hs_ts:/wave/params_hs_ts" \
    "params_zc:/wave/params_zc" \
    "params_tdSIG:/wave/params_hs_tdsig" \
    "grid_stats:/wave/grid_stats" \
    "timing:/wave/reconstruction_timing" \
    "params_gen:/wave/summary_gen" ; do
    name="${spec%%:*}"; topic="${spec#*:}"
    ROS_MASTER_URI="$REC_URI" rostopic echo -p "$topic" \
      > "$OUT/${prefix}_${name}.csv" 2>/dev/null &
    CSV_PIDS="$CSV_PIDS $!"
  done
}

stop_csv_recorders() {
  local p
  for p in $CSV_PIDS; do kill_tree "$p"; done
  CSV_PIDS=""
}

stop_rec_stack() {
  stop_csv_recorders
  [ -n "$REC_PID" ] && kill_tree "$REC_PID"
  REC_PID=""; STARTED_REC=0
}

stop_generator() {
  [ -n "$GEN_PID" ] && kill_tree "$GEN_PID"
  GEN_PID=""; STARTED_GEN=0
}

stop_rec_master() {
  [ -n "$MASTER_PID" ] && kill_tree "$MASTER_PID"
  MASTER_PID=""; STARTED_MASTER=0
}

cleanup() {
  local rc=$?
  echo
  echo "[cleanup] 停止本实例（退出码 $rc）..."
  stop_csv_recorders
  stop_rec_stack
  stop_generator
  stop_rec_master
  sleep 2
  echo "[cleanup] 本实例残留: $(pgrep -cf "ROS_MASTER_URI=http://localhost:${REC_MASTER_PORT}" || echo 0)"
  echo "[cleanup] ★ 未触碰 11311 / 11411 与其它工作空间"
}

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
print(sum(1 for x in r if x.get("gen_hs_m", "") not in ("", "nan", "NaN")))
PY
)
      [ "${rows:-0}" -ge 3 ] && return 0
    fi
    sleep 3; n=$((n + 3))
  done
  return 1
}

# ---------- 主流程 ----------
main() {
  mkdir -p "$OUT"

  if [ "$DRYRUN" = "1" ]; then
    echo "=== DRYRUN（零副作用）==="
    echo "prefix      : $PREFIX_BASE"
    echo "master      : 生成 $GEN_URI / 重建 $REC_URI（不碰 11311/11411）"
    echo "udp         : $UDP_CLOUD_PORT / $UDP_PARAMS_PORT"
    echo "level_mode  : $SPEC_LEVEL_MODE"
    echo "每格        : 预热90 + 收敛${CONVERGE} + 测量${MEASURE} + 收尾${TAIL}"
    echo "端口预检:"
    check_ports_free
    local cell
    for cell in $CELLS; do
      echo "  $cell :: hs=$(cell_hs "$cell") dir=$COND_DIR npts=$N_PTS gen_lx=$GEN_LX"
    done
    echo "预估总时长: $(( $(echo $CELLS | wc -w) * SLOT_SEC / 60 )) min"
    return 0
  fi

  echo "================================================================"
  echo " 第 5.3 轮：集合谱能量口径在线验证（长峰，5 工况）"
  echo "================================================================"
  # ★ 必须 source ROS 环境：否则 ROS_PACKAGE_PATH 只有 /opt，
  #   roslaunch 会报 "xxx.launch is neither a launch file in package"
  #   （set -u 下 source setup.bash 可能引用未定义变量，需临时关闭）
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
  # shellcheck disable=SC1091
  source "$ROOT/devel/setup.bash"
  set -u
  if ! rospack find chapter10_tutorials >/dev/null 2>&1; then
    echo "✗ chapter10_tutorials 未在 ROS_PACKAGE_PATH 中（source 失败）"
    return 1
  fi
  echo " 包路径  : $(rospack find chapter10_tutorials)"
  echo " 前缀    : $PREFIX_BASE"
  echo " 隔离      : 生成 master :$GEN_MASTER_PORT / 重建 master :$REC_MASTER_PORT"
  echo "             UDP $UDP_CLOUD_PORT/$UDP_PARAMS_PORT（避开 5000/5001、5010/5011）"
  echo " level_mode: $SPEC_LEVEL_MODE（对照量见 probe_spec_diag 的 Hm0_spec_raw）"
  echo " 口径      : Hs=$CELLS，dir=${COND_DIR}°，${N_PTS} 点/帧，长峰，r=${PROBE_R} 单探针"
  echo

  reap_own_leftovers
  check_ports_free || { echo "✗ 端口被占，中止"; return 1; }
  start_rec_master || return 1

  echo "idx,cell,hs,dir,level_mode,prefix,converge_sec,measure_sec" > "$MANIFEST"

  local idx=0 total cell
  total=$(echo $CELLS | wc -w)
  echo "计划 $total 格"; echo

  for cell in $CELLS; do
    idx=$((idx + 1))
    CUR_PREFIX="${PREFIX_BASE}_${cell}"
    CUR_CELL="$cell"
    local hs; hs="$(cell_hs "$cell")"

    echo "-------------------------------------------------------------"
    echo "[$idx/$total] $CUR_PREFIX  Hs=$hs dir=$COND_DIR"
    echo "-------------------------------------------------------------"
    echo "$idx,$cell,$hs,$COND_DIR,$SPEC_LEVEL_MODE,$CUR_PREFIX,$CONVERGE,$MEASURE" >> "$MANIFEST"

    start_generator "$hs" "$COND_DIR"
    echo "[$idx] 生成端启动（PID $GEN_PID）"
    sleep 10
    if ! kill -0 "$GEN_PID" 2>/dev/null; then
      echo "[$idx] ✗ 生成端已退出，跳过"; tail -15 "/tmp/${CUR_PREFIX}_gen.log"; stop_generator; continue
    fi

    start_rec_stack "$CUR_PREFIX"
    echo "[$idx] 重建栈已启动（PID $REC_PID）"
    start_csv_recorders "$CUR_PREFIX"
    echo "[$idx] CSV 记录器 $(echo $CSV_PIDS | wc -w) 路"

    if wait_for_cloud 240; then
      echo "[$idx] 链路已通，进入测量窗 ${RUN_SEC}s"
    else
      echo "[$idx] ⚠ 240s 未见有效真值（继续，数据可能无效）"
    fi

    sleep "$RUN_SEC"
    echo "[$idx] 收尾..."
    sleep "$TAIL"
    stop_rec_stack
    stop_generator
    sleep 5

    local rows=0 dg=0
    [ -f "$OUT/${CUR_PREFIX}_series.csv" ] && rows=$(wc -l < "$OUT/${CUR_PREFIX}_series.csv")
    [ -f "$OUT/${CUR_PREFIX}_probe_spec_diag.csv" ] && dg=$(wc -l < "$OUT/${CUR_PREFIX}_probe_spec_diag.csv")
    echo "[$idx] 完成：series=$rows 行, spec_diag=$dg 行"
  done

  echo
  echo "================ 全部 $total 格完成 ================"
  echo "数据：$OUT/${PREFIX_BASE}_*"
  return 0
}

trap cleanup EXIT INT TERM HUP
main
exit $?
