#!/usr/bin/env bash
# =====================================================================
# 第 4.2 轮：噪点注入 × 过滤消融 12 格 编排脚本（长峰线，本机生成版）
#
# 规格：src/docs/superpowers/specs/2026-10-29-round42-noise-injection-design.md
#
# 与 R3.11v2（r40 前缀）的差异：
#   - 视场 2×2→6×6 m（S_SIZE=6，N_PTS=36，GEN_XOFF=-3.0，R4.1 口径）
#   - 探针：单探针→3×3 自动网格（省略 zc_probe_centers 即自动），半径 1.5→1.0 m
#   - 海况：Hs 扫描→固定 Hs=2.0 m、dir=45°；自变量改为 噪点剂量 K × 模式 × 过滤
#   - 12 格 = K∈{0,4,12,24} × 模式{uniform,surface} × 过滤 F0-F3（head-K 注入，seed 2028）
#   - gen 侧：noise_* 透传 + UDP 5020/5021（Fix Round 1：5000/5001 与 5010/5011 均已被
#     sp 双实例 r52ac1_h40/r52ac2_h05 占用，长峰 R4.2 改用 5020/5021，可环境变量覆盖）
#   - eval 侧：六开关过滤消融（ftag_args）+ 探针/自适应/缓冲参数；Fix Round 2 起 eval
#     挂独立 master 11499（gen 独立 master 11399），与 sp 默认 master 11311 图隔离
#   - DRYRUN=1 只打印每格参数串，无任何副作用（不 roscore/pkill/写盘）
#
# 安全红线（同 R2.9/2.10/3.x）：
#   - pkill 一律带 [w] 首字符防自匹配
#   - pkill 按工作空间路径/csv_prefix 作用域化，绝不跨工作空间匹配（sp 双实例并行运行中）
#   - 只按 launch 文件名定位本实例
#   - 绝不 pkill -f rosmaster（只按端口级模式清本脚本拉起的 11399/11499 实例 master）
#   - Fix Round 2：eval 独立 master :11499、gen 独立 master :11399、UDP 5020/5021；
#     sp 双实例 master 实测 c1=-p 11311、c2=-p 11411——绝不跨工作空间杀进程、绝不碰 11311/11411
# =====================================================================
set -uo pipefail

# ---------- 可配置项 ----------
ROOT=/home/ouc/catkin_ws
TUT="$ROOT/src/chapter10_tutorials"
OUT="$ROOT/wave_eval"
GEN_MASTER_PORT=11399
GEN_LAUNCH=wave_gen_local_r210.launch
# R4.2 Fix Round 1：UDP 端口——5000/5001 与 5010/5011 均被 sp 双实例（r52ac1/r52ac2）
# 占用，长峰 R4.2 使用 5020/5021；再冲突时用环境变量改口
UDP_CLOUD_PORT="${UDP_CLOUD_PORT:-5020}"
UDP_PARAMS_PORT="${UDP_PARAMS_PORT:-5021}"
# R4.2 Fix Round 2：eval 独立 master（:11499）——避免与默认 11311 上运行的 sp 并行栈
# 同名节点互顶 / rosparam 在线互改；gen 侧独立 master 见 GEN_MASTER_PORT=11399
EVAL_MASTER_PORT="${EVAL_MASTER_PORT:-11499}"

# 每格时序（与 R2.9/2.10 相同：滑窗 300 s 是硬成本）
CONVERGE="${CONVERGE:-300}"
MEASURE="${MEASURE:-300}"
TAIL="${TAIL:-40}"
RUN_SEC=$((CONVERGE + MEASURE))
SLOT_SEC=$((RUN_SEC + TAIL))

# 格子子集选择（冒烟/续跑用）
CELLS="${CELLS:-A1 A2 A3 A4 A5 A6 A6b A7 A7b B1 B2 B3}"
SNAP_CELLS="${SNAP_CELLS:-A5 B3}"
DRYRUN="${DRYRUN:-0}"

# 探针（R4.1 口径：3×3 自动网格——省略 zc_probe_centers 即自动，绝不显式传点；
# probe_grid_nx/ny 不传，保持 launch 默认 3×3）
PROBE_R="${PROBE_R:-1.0}"
LEGACY_ENABLE="${LEGACY_ENABLE:-false}"

# R4.2：噪点种子（gen 侧）/ 探针自适应开关（eval 侧）
NOISE_SEED="${NOISE_SEED:-2028}"
ADAPTIVE="${ADAPTIVE:-true}"

# Ochi 双峰（与 R2.6~2.10 一致）
OCHI_L1=1.5; OCHI_L2=3.0; OCHI_RATIO=2.0; OCHI_FRAC2=0.35; N_COMP=10

# 几何：拟合域 9 m 居中；生成域 x 两端各延伸 0 m；密度 1 点/m²（R4.1 口径 6×6）
S_SIZE=6
EXT_X=0
GEN_LX=$((S_SIZE + 2 * EXT_X))          # 6
GEN_XOFF="$(python3 -c "print(-($GEN_LX)/2.0)")"   # -3.0
N_PTS=$((GEN_LX * S_SIZE))              # 36

# 海况固定（本轮不做 Hs 扫描；自变量是噪点剂量 K）
COND_HS="2.0"
COND_DIR="45"
# 噪点垂直参数现算（避免写死漂移）：z 范围 ±0.75*Hs，sigma_z=0.1*Hs → -1.50/1.50/0.20
NOISE_Z_MIN="$(python3 -c "print('%.2f'%(-0.75*$COND_HS))")"
NOISE_Z_MAX="$(python3 -c "print('%.2f'%(0.75*$COND_HS))")"
NOISE_SIGMA_Z="$(python3 -c "print('%.2f'%(0.1*$COND_HS))")"

PREFIX_BASE="${PREFIX:-r52_$(date +%Y%m%d_%H%M%S)}"
MANIFEST="$OUT/${PREFIX_BASE}_manifest.csv"

# ---------- 12 格映射（R4.2 核心：K × 模式 × 过滤） ----------
cell_k() {  # → 噪点剂量 K（点/帧；36 点帧的 0/11/33/67%）
  case "$1" in
    A1|A2|A6b|A7b) echo "0" ;;
    A3)            echo "4" ;;
    A4|A6|A7|B1)   echo "12" ;;
    A5|B2|B3)      echo "24" ;;
    *)             echo "0" ;;
  esac
}

cell_mode() {  # → 噪点位置模式（K=0 格无噪点，占位 "-"）
  case "$1" in
    A3|A4|A5|A6|A7) echo "uniform" ;;
    B1|B2|B3)       echo "surface" ;;
    A1|A2|A6b|A7b)  echo "-" ;;
    *)              echo "-" ;;
  esac
}

cell_ftag() {  # → 过滤消融标签（F0 全关 / F1 全开 / F2 仅时间域 / F3 仅 ror+sor）
  case "$1" in
    A1|B3)             echo "F0" ;;
    A2|A3|A4|A5|B1|B2) echo "F1" ;;
    A6|A6b)            echo "F2" ;;
    A7|A7b)            echo "F3" ;;
    *)                 echo "F1" ;;
  esac
}

# F-tag → eval 六开关（全显式传参，不留 launch 默认值）
ftag_args() {
  case "$1" in
    F0) echo "prefilter_enable:=false prefilter_mad_enable:=false ror_enable:=false temporal_enable:=false sor_enable:=false mcf_enable:=false" ;;
    F1) echo "prefilter_enable:=true prefilter_mad_enable:=true ror_enable:=true temporal_enable:=true sor_enable:=true mcf_enable:=true" ;;
    F2) echo "prefilter_enable:=false prefilter_mad_enable:=false ror_enable:=false temporal_enable:=true sor_enable:=false mcf_enable:=false" ;;
    F3) echo "prefilter_enable:=false prefilter_mad_enable:=false ror_enable:=false temporal_enable:=false sor_enable:=true mcf_enable:=false" ;;
    *) echo "prefilter_enable:=true prefilter_mad_enable:=true ror_enable:=true temporal_enable:=true sor_enable:=true mcf_enable:=true" ;;
  esac
}

cell_nm() {  # → "n_random n_wander"（R4.2：n_random=K，n_wander=0）
  echo "$(cell_k "$1") 0"
}

nominal_left() {  # 名义真值点 = N_PTS - K（仅记录，不作分析轴）
  python3 -c "print(round($N_PTS - $1))"
}

cell_noise_args() {  # K>0 → gen 侧噪点注入参数；K=0 → 空串（不传任何 noise 注入参数）
  local k mode
  k="$(cell_k "$1")"
  [ "$k" -eq 0 ] && { echo ""; return; }
  mode="$(cell_mode "$1")"
  echo "noise_enable:=true noise_mode:=$mode noise_per_frame:=$k noise_z_min:=$NOISE_Z_MIN noise_z_max:=$NOISE_Z_MAX noise_sigma_z:=$NOISE_SIGMA_Z"
}

# ---------- 全局状态 ----------
CUR_PREFIX=""
CUR_CELL=""
C_LAUNCH_PID=""
G_LAUNCH_PID=""
E_MASTER_PID=""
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
  # R4.2 Fix Round 2：eval 独立 master 按已记录 PID 回收（与上方 launch 同款 kill -9）
  [ -n "$E_MASTER_PID" ] && kill -9 "$E_MASTER_PID" 2>/dev/null
  # R4.2 Fix Round 1：全部作用域化——eval roslaunch 按本实例 csv_prefix 前缀匹配，
  # 节点按本工作空间全路径匹配；sp 双实例（r52ac1/r52ac2 前缀 + 另一工作空间路径）均不命中
  pkill -9 -f "[w]ave_udp_eval.launch.*csv_prefix:=${PREFIX_BASE}" 2>/dev/null
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_pointcloud_udp_receiver.py" 2>/dev/null
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_reconstruction.py" 2>/dev/null
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_reconstruction_eval.py" 2>/dev/null
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_reconstruction_csv_logger.py" 2>/dev/null
  if [ "$G_STARTED" = "1" ]; then
    stop_generator
  fi
  # 只清本脚本的 11399/11499 实例 master（端口级作用域；绝不碰 sp 的 11311/11411）
  pkill -9 -f "[r]osmaster --core -p $GEN_MASTER_PORT" 2>/dev/null
  pkill -9 -f "[r]oscore -p $GEN_MASTER_PORT" 2>/dev/null
  pkill -9 -f "[r]osmaster --core -p $EVAL_MASTER_PORT" 2>/dev/null
  pkill -9 -f "[r]oscore -p $EVAL_MASTER_PORT" 2>/dev/null
  sleep 2
  # R4.2 Fix：残留计数同样按本工作空间路径作用域（否则会把并行实例误计入）
  echo "[cleanup] 残留: $(pgrep -cf '/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_(reconstruction|pointcloud_udp_receiver|irregular_publisher_portable)' || echo 0)"
}

# ---------- 本机生成端（独立 master :11399，UDP 5020/5021，见 UDP_CLOUD_PORT/UDP_PARAMS_PORT） ----------
start_generator() {
  local hs="$1" dir="$2" extra
  extra="$(cell_noise_args "$CUR_CELL")"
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
      udp_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" noise_seed:="$NOISE_SEED" \
      $extra > "/tmp/${CUR_PREFIX}_gen.log" 2>&1 &
  G_LAUNCH_PID=$!
  G_STARTED=1
}

stop_generator() {
  # R4.2 Fix Round 1：gen launch 与并行实例同名且父进程 cmdline 无 csv_prefix，无法 -f 区分——
  # 父进程一律用本脚本记录的 G_LAUNCH_PID 按进程组回收，绝不按名 pgrep/pkill gen launch
  local rpid="$G_LAUNCH_PID"
  if [ -n "$rpid" ]; then
    pkill -9 -P "$rpid" 2>/dev/null
    kill -9 "$rpid" 2>/dev/null
  fi
  # 生成器节点 cmdline 含本工作空间全路径，按路径安全兜底
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_irregular_publisher_portable.py" 2>/dev/null
  G_STARTED=0
}

wait_for_generator() {
  local timeout="${1:-60}" n=0
  while [ "$n" -lt "$timeout" ]; do
    # R4.2 Fix：按记录 PID 探活——按 launch 名 pgrep 会误匹配并行实例的同名 gen 进程
    if [ -n "$G_LAUNCH_PID" ] && kill -0 "$G_LAUNCH_PID" 2>/dev/null; then
      return 0
    fi
    sleep 2
    n=$((n + 2))
  done
  return 1
}

check_generator_alive() {
  [ -n "$G_LAUNCH_PID" ] && kill -0 "$G_LAUNCH_PID" 2>/dev/null
}

# ---------- master 管理（Fix Round 2：gen=11399 / eval=11499 双独立，绝不碰 11311/11411） ----------
ensure_rosmaster() {
  # 端口判定（原 pgrep [r]osmaster --core 无端口作用域，会把 sp 的 11311/11411 master
  # 误判为本线 master）；被占=已有本线实例，语义=跳过启动直接复用
  if ss -ltn 2>/dev/null | grep -q ":$GEN_MASTER_PORT "; then
    echo "[init] gen master :$GEN_MASTER_PORT 已在（复用既有实例）"
    return 0
  fi
  echo "[init] 启动 gen master（:$GEN_MASTER_PORT）..."
  nohup roscore -p "$GEN_MASTER_PORT" > /tmp/roscore_r42_gen.log 2>&1 &
  sleep 6
}

ensure_eval_master() {
  # eval 独立 master：端口被占=未知进程/既有实例——绝不抢杀，直接 ABORT
  if ss -ltn 2>/dev/null | grep -q ":$EVAL_MASTER_PORT "; then
    echo "[ABORT] 端口 $EVAL_MASTER_PORT 已被占用；本脚本不抢端口，请处理占用者或改 EVAL_MASTER_PORT" >&2
    exit 1
  fi
  echo "[init] 启动 eval 独立 master（:$EVAL_MASTER_PORT）..."
  ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" \
    nohup roscore -p "$EVAL_MASTER_PORT" > "/tmp/${PREFIX_BASE}_evalmaster.log" 2>&1 &
  E_MASTER_PID=$!
  # 就绪等待：sleep 循环 + ss 复查，最多 ~10 s
  local n=0
  while [ "$n" -lt 10 ]; do
    if ss -ltn 2>/dev/null | grep -q ":$EVAL_MASTER_PORT "; then
      echo "[init] eval master 就绪（PID $E_MASTER_PID）"
      return 0
    fi
    sleep 1
    n=$((n + 1))
  done
  echo "[ABORT] eval master :$EVAL_MASTER_PORT 启动超时（log=/tmp/${PREFIX_BASE}_evalmaster.log）" >&2
  exit 1
}

# ---------- C 机重建栈（eval 独立 master :11499，c9 口径固定 9m 拟合窗） ----------

start_c_stack() {
  local prefix="$1"
  cd "$TUT" || return 1
  . "$ROOT/devel/setup.bash" 2>/dev/null
  # R4.2 Fix Round 2：以下 rosparam 全部挂 eval 独立 master（:11499）——原来落在默认
  # 11311 上，会在线改写 sp 并行栈的同名运行参数（隔离缺口）
  # R3.4：点饥饿极限——点数门降至 1/1（用户指令；默认 30/15 会把稀疏帧全拒）
  ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" rosparam set /livox_wave_processor/min_points 1
  ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" rosparam set /livox_wave_processor/min_points_soft 1
  # R3.4：潮位点门 50→1（直接改 wave_reconstruction.launch）+ 空间 SIG 探针点门 6→1
  # 多帧积累已从代码删除（每帧直接处理；潮位/梯度/空间SIG 本就时间窗累积）
  ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" rosparam set /livox_wave_processor/tide_min_points 1
  # R3.6：lse_spectrum 谱窗 120→300 s（用户指令：长窗降低 df、提高 Hm0/Tp 谱分辨率）
  ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" rosparam set /livox_wave_processor/lse_spec_window_sec 300.0
  # R3.7：自适应双带边界 + 分带值发布（spec 2026-10-23-round37-adaptive-band）
  ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" rosparam set /livox_wave_processor/lse_spec_band_adaptive true
  ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" rosparam set /livox_wave_processor/lse_spec_tp_ratio 2.0
  ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" rosparam set /livox_wave_processor/lse_spec_band_halfwidth 1.35
  ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" rosparam set /livox_wave_processor/sig_probe_min_points 1
  # R4.2：过滤六开关由 ftag_args 按格显式传入；探针省略 centers=自动 3×3 网格
  # Fix Round 2：eval 栈挂独立 master（:11499），与 sp 默认图（11311）隔离；
  # 续行符单 \（Round 1 误写 \\，语义=字面 \ 尾参+命令终止，eval 栈必然启动失败）
  ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" \
    setsid roslaunch chapter10_tutorials wave_udp_eval.launch \
    csv_prefix:="$prefix" \
    x_min:="-3.0" x_max:="3.0" y_min:="-3.0" y_max:="3.0" \
    zc_probe_radii:="$PROBE_R" \
    zc_probe_min_points:=1 dir_lse_buf_max:=250000 \
    zc_probe_adaptive_enable:="$ADAPTIVE" \
    udp_cloud_port:="$UDP_CLOUD_PORT" udp_params_port:="$UDP_PARAMS_PORT" \
    rviz_enable:=false foxglove_enable:=false \
    hs_apod_enable:="$LEGACY_ENABLE" zc_h13_cal_enable:="$LEGACY_ENABLE" \
    $(ftag_args "$(cell_ftag "$CUR_CELL")") \
    > "/tmp/${prefix}_launch.log" 2>&1 &
  C_LAUNCH_PID=$!
  # R3.7：轮首预热 90 s（4σ 参考链路建立）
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
    # Fix Round 2：记录器挂 eval 独立 master（:11499）——录本实例图的话题；
    # 原来经默认 11311 解析，会录到 sp 图的话题或录空
    ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" \
      rostopic echo -p "$topic" > "$OUT/${prefix}_${name}.csv" 2>/dev/null &
    CSV_PIDS="$CSV_PIDS $!"
  done
}

stop_csv_recorders() {
  # R4.2 Fix Round 1：rostopic echo 由本脚本启动且 PID 已记录在 CSV_PIDS——按 PID 精确回收；
  # 原 `pkill -f "rostopic echo -p /wave"` 无作用域，会误杀并行实例的同款记录器，故废除
  local p
  for p in $CSV_PIDS; do
    kill -9 "$p" 2>/dev/null || true
  done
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
  # Fix Round 2：快照脚本是 rospy Subscriber，同样挂 eval 独立 master（:11499）
  ROS_MASTER_URI="http://localhost:${EVAL_MASTER_PORT}" \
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
  # R4.2 Fix：快照脚本以 $TUT/scripts 全路径启动（cmdline 含全路径），按路径作用域兜底
  pkill -f "/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/[s]napshot_cloud_r210.py" 2>/dev/null || true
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
    echo "[dryrun] 零副作用模式：不启动 gen master(:$GEN_MASTER_PORT)/eval master(:$EVAL_MASTER_PORT)、不 pkill、不写盘"
    local cell k mode ftag
    for cell in $CELLS; do
      k="$(cell_k "$cell")"; mode="$(cell_mode "$cell")"; ftag="$(cell_ftag "$cell")"
      echo "[dryrun] $cell (K=$k mode=$mode ftag=$ftag) :: gen: hs:=$COND_HS dir_deg:=$COND_DIR gen_length_x:=$GEN_LX x_offset:=$GEN_XOFF width_y:=$S_SIZE n_points:=$N_PTS holes_x_min:=-1.0 holes_x_max:=1.0 udp_port:=${UDP_CLOUD_PORT} udp_params_port:=${UDP_PARAMS_PORT} noise_seed:=$NOISE_SEED $(cell_noise_args "$cell")"
      echo "[dryrun] $cell (K=$k mode=$mode ftag=$ftag) :: eval: x_min:=-3.0 x_max:=3.0 y_min:=-3.0 y_max:=3.0 zc_probe_radii:=$PROBE_R zc_probe_min_points:=1 dir_lse_buf_max:=250000 zc_probe_adaptive_enable:=$ADAPTIVE udp_cloud_port:=${UDP_CLOUD_PORT} udp_params_port:=${UDP_PARAMS_PORT} $(ftag_args "$ftag")"
    done
    return 0
  fi

  echo "================================================================"
  echo " 第 4.2 轮：噪点注入 × 过滤消融 12 格（R4.1 口径 6×6 m / 36 点帧，UDP ${UDP_CLOUD_PORT}-${UDP_PARAMS_PORT}）"
  echo "================================================================"
  echo " 前缀基名 : $PREFIX_BASE"
  echo " 生成端   : 本机 $GEN_LAUNCH（独立 master :$GEN_MASTER_PORT，UDP 回环 ${UDP_CLOUD_PORT}/${UDP_PARAMS_PORT}）"
  echo " 重建端   : wave_udp_eval（eval 独立 master :$EVAL_MASTER_PORT，与 sp 默认 master 11311 图隔离）"
  echo " 探针     : 3×3 自动网格 r=${PROBE_R} m（省略 centers 即自动），min_points=1，buf_max=250000"
  echo " 每格     : 收敛 ${CONVERGE}s + 测量 ${MEASURE}s + 收尾 ${TAIL}s"
  echo " 口径     : Hs=${COND_HS} m 固定，dir=${COND_DIR}°，$N_PTS 点/帧，噪点 K×模式×过滤 F0-F3"
  echo " 矩阵     : ${CELLS}"
  echo

  # R4.2 Fix Round 1：端口预检守卫——云/参数 UDP 端口被占则拒绝启动（绝不杀未知占用者）
  local _pt
  for _pt in "$UDP_CLOUD_PORT" "$UDP_PARAMS_PORT"; do
    if ss -ulnp 2>/dev/null | grep -q ":${_pt} "; then
      echo "[ABORT] UDP ${_pt} 已被占用（可能是并行实例栈）；本脚本不抢端口，请改 UDP_CLOUD_PORT/UDP_PARAMS_PORT 或先停占用者" >&2
      exit 1
    fi
  done
  # 11399：沿袭既有清理——模式含 `-p $GEN_MASTER_PORT`，只命中本线实例 master
  # （Fix Round 2 如实描述：sp 双实例 master 实测 c1=-p 11311、c2=-p 11411；本脚本
  #   gen=11399、eval=11499，均不与 sp 冲突，端口级模式不可能匹配 sp master）
  if ss -ltn 2>/dev/null | grep -q ":$GEN_MASTER_PORT "; then
    echo "[提示] 端口 $GEN_MASTER_PORT 已被占用（可能残留实例 master），先清理"
    pkill -9 -f "[r]osmaster --core -p $GEN_MASTER_PORT" 2>/dev/null
    sleep 1
  fi
  ensure_rosmaster
  ensure_eval_master

  # R4.2 fix4：manifest 头仅在文件不存在/为空时写（同前缀补跑格不得截断既有清单）
  if [ ! -s "$MANIFEST" ]; then
    echo "idx,cell,n_random,n_wander,nominal_left,hs,dir,prefix,converge_sec,measure_sec,noise_k,noise_mode,filter_tag" > "$MANIFEST"
  fi

  local idx=0
  local total
  total=$(echo $CELLS | wc -w)
  local cell n_r n_m nl k mode ftag
  echo "计划 $total 格"
  echo

  for cell in $CELLS; do
    read -r n_r n_m <<< "$(cell_nm "$cell")"
    nl="$(nominal_left "$n_r")"
    k="$(cell_k "$cell")"; mode="$(cell_mode "$cell")"; ftag="$(cell_ftag "$cell")"
    idx=$((idx + 1))
    CUR_PREFIX="${PREFIX_BASE}_${cell}"
    CUR_CELL="$cell"

    echo "-------------------------------------------------------------"
    echo "[$idx/$total] $CUR_PREFIX  Hs=$COND_HS dir=$COND_DIR  K=$k($mode) 过滤=$ftag 名义真值=$nl"
    echo "-------------------------------------------------------------"
    echo "$idx,$cell,$n_r,$n_m,$nl,$COND_HS,$COND_DIR,$CUR_PREFIX,$CONVERGE,$MEASURE,$k,$mode,$ftag" >> "$MANIFEST"

    # 1) 本机生成实例（按格注入噪点；独立 master 自动拉起）
    start_generator "$COND_HS" "$COND_DIR"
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

    # 2) C 机接收 + 重建 + 评估（9m 拟合窗，3×3 自动探针网格）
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
  # R4.2 Fix Round 1：与 cleanup 同规则（csv_prefix 前缀 / 本工作空间全路径作用域）
  pkill -9 -f "[w]ave_udp_eval.launch.*csv_prefix:=${PREFIX_BASE}" 2>/dev/null
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_pointcloud_udp_receiver.py" 2>/dev/null
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_reconstruction.py" 2>/dev/null
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_reconstruction_eval.py" 2>/dev/null
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_reconstruction_csv_logger.py" 2>/dev/null
  sleep 3
}

N_CELLS=$(echo $CELLS | wc -w)
# R4.2 fix3：预算含每格 90s 预热与余量（12 格实测 8580s 不足，B2 测量窗被截断）
WATCHDOG_SEC=$(( N_CELLS * (SLOT_SEC + 90) + 1800 ))
if [ "$DRYRUN" != "1" ]; then
(
  sleep "$WATCHDOG_SEC"
  echo "[watchdog] 超时 ${WATCHDOG_SEC}s，强制清理" >&2
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_reconstruction" 2>/dev/null
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_pointcloud_udp_receiver.py" 2>/dev/null
  # R4.2 Fix Round 1：原 `[w]ave_gen_local_r210` 按名匹配已删除——gen launch 与并行实例
  # 同名且父进程 cmdline 无 csv_prefix，无法 -f 区分；父进程由 stop_generator 的
  # PID/进程组回收，此处仅按本工作空间全路径兜底清理生成器节点
  pkill -9 -f "/home/ouc/catkin_ws/src/chapter10_tutorials/src/[w]ave_irregular_publisher_portable.py" 2>/dev/null
  pkill -9 -f "[r]osmaster --core -p $GEN_MASTER_PORT" 2>/dev/null
  # Fix Round 2：超时强清同样按端口回收 eval 独立 master（不伤 11311/11411）
  pkill -9 -f "[r]osmaster --core -p $EVAL_MASTER_PORT" 2>/dev/null
  pkill -9 -f "[r]oscore -p $EVAL_MASTER_PORT" 2>/dev/null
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
