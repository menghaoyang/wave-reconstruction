#!/usr/bin/env bash
# =====================================================================
# 第 2.7 轮：拟合域极缩（L=20 / 12 m）下的 A→C 跨机闭环实验
#
# 链路：A 机（生成端 192.168.2.51, eno1）
#        --网线--> C 机（重建端 192.168.2.150, enp1s0）
#       A 机用**独立实例**（独立目录/独立 ROS master 11399/独立 UDP 目标），
#       与 A→B 的实验互不干扰。
#
# 与第 2.6 轮的差异：
#   1. 域尺寸由 50→30 m 改为 **20 / 12 m**（L/λp1 下探到 0.074）
#   2. 探针半径 2.0 → **1.5 m**
#   3. 点云由 A 机经 UDP 送来（不再本地生成）
#   4. 谱型仍为 Ochi-Hubble 双峰（λ1=1.5 / λ2=3.0 / τ=2.0 / w2=0.35 / N=10 等能量），
#      两个谱峰周期由重建端 /wave/params_tp_dual 分别给出
#
# 结构沿用第 2.6 轮加固版式：主流程封装进 main()（bash 先完整解析函数体，
# 运行期编辑脚本不破坏执行）+ trap cleanup + 独立看门狗兜底。
#
# 用法：
#   setsid bash scripts/run_round2_7_domain_sweep.sh > /tmp/round27_main.log 2>&1 &
#
# 环境变量可覆盖（冒烟测试用）：
#   CONDS_STR : 工况列表，如 "2.0 45"
#   DOMAINS   : 域尺寸列表，如 "20"
#   CONVERGE MEASURE TAIL : 每格时序（s）
#   PREFIX    : 输出前缀基名
#
# ★★★ 安全红线：清理时绝不影响 A→B 与 A→C 的独立性 ★★★
#   A 机上可能**同时**跑着给 B 机的实例（B 用 wave_a2b_udp.launch + wave_a2b_pub.py，
#   master 在默认端口 11311）。因此：
#     ✗ 禁止 `pkill -f wave_irregular_publisher`（程序名匹配会打到别人的实例）
#     ✗ 禁止 `pkill -f rosmaster`           （会杀掉 B 的 master 11311）
#     ✓ 只按**本实例唯一标识**操作：launch 文件名 wave_gen_for_c.launch
#       找到本实例 roslaunch 的 PID 后 `pkill -P <PID>` 只杀它的子进程
# 本脚本所有 A 机清理路径（stop_a_generator / check_a_alive / 看门狗）均已按此实现。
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

# 每格时序
# 时序：CONVERGE 是硬成本——ZC/4σ/SIG 的滑动窗都是 300 s，窗未满时输出全为
# NaN（实测前约 130 行无值），故不能压缩。MEASURE 按需求给 5 min。
CONVERGE="${CONVERGE:-300}"
MEASURE="${MEASURE:-300}"
TAIL="${TAIL:-40}"
RUN_SEC=$((CONVERGE + MEASURE))
SLOT_SEC=$((RUN_SEC + TAIL))

# 探针半径（第 2.7 轮）
PROBE_R="${PROBE_R:-1.5}"
PROBE_NX="${PROBE_NX:-12}"
PROBE_NY="${PROBE_NY:-12}"
# 旧口径对照开关：置 true 时额外发布 hs_apod / hs_zc_cal（记录"事后系数修正"的
# 对照证据）。生产默认 false —— 主口径为时域 4σ 与时域 SIG（无标定常数）。
LEGACY_ENABLE="${LEGACY_ENABLE:-true}"

# 谱参数（与第 2.6 轮一致）
OCHI_L1="${OCHI_L1:-1.5}"
OCHI_L2="${OCHI_L2:-3.0}"
OCHI_RATIO="${OCHI_RATIO:-2.0}"
OCHI_FRAC2="${OCHI_FRAC2:-0.35}"
N_COMP="${N_COMP:-10}"

# 矩阵：7 工况 × 2 域尺寸 = 14 格
# 矩阵：3 工况 × 2 域尺寸 = 6 格
# 本轮只测 Hs=4.0（最严苛：λp1=162.4 m ⇒ L/λp1 仅 0.123 / 0.074），
# 三个浪向覆盖法向入射（5°）、斜入射（45°）、切向入射（90°）。
CONDS_STR="${CONDS_STR:-4.0:5 4.0:45 4.0:90}"
DOMAINS_STR="${DOMAINS:-20 12}"

PREFIX_BASE="${PREFIX:-r27_$(date +%Y%m%d_%H%M%S)}"
MANIFEST="$OUT/${PREFIX_BASE}_manifest.csv"

# 域尺寸 → 点数（密度恒定 6.25 点/m²）
density_npoints() {
  local L="$1"
  python3 -c "print(int(round(6.25*($L)**2)))"
}

# ---------- 全局状态（cleanup 用） ----------
CUR_PREFIX=""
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
  pkill -9 -f "[s]pectrum_splitter" 2>/dev/null
  if [ "$A_STARTED" = "1" ]; then
    stop_a_generator
  fi
  sleep 2
  echo "[cleanup] 残留: $(pgrep -cf '[w]ave_reconstruction|[w]ave_pointcloud' || echo 0)"
}

# ---------- A 机控制 ----------
start_a_generator() {
  local hs="$1" dir="$2" S="$3" npts="$4"
  local xoff logf
  xoff="$(python3 -c "print(-($S)/2.0)")"
  logf="${A_LOG_DIR}_${CUR_PREFIX}.log"
  ssh -o ConnectTimeout=10 "$A_SSH" "mkdir -p $A_LOG_DIR" 2>/dev/null
  ssh -o ConnectTimeout=10 "$A_SSH" \
    "nohup bash -lc 'source \$HOME/catkin_ws/devel/setup.bash && \
      ROS_MASTER_URI=http://localhost:${A_MASTER_PORT} \
      roslaunch ${A_LAUNCH} \
        hs:=$hs dir_deg:=$dir S:=$S n_points:=$npts x_offset:=$xoff \
        sea_state_schedule:=$hs,$hs sea_state_dir_list:=$dir,$dir \
        sea_state_duration:=2000 transition_duration:=10 \
        ochi_lambda1:=$OCHI_L1 ochi_lambda2:=$OCHI_L2 \
        ochi_frac2:=$OCHI_FRAC2 ochi_tp_ratio:=$OCHI_RATIO \
        n_components:=$N_COMP' > '$logf' 2>&1 &" 2>/dev/null
  A_STARTED=1
  LAST_A_LOG="$logf"
}

stop_a_generator() {
  # ★ 安全红线：只清理**本实例**，绝不动 A→B 的进程。
  # A 机上可能同时跑着 B 的实例（B 用 wave_a2b_udp.launch + wave_a2b_pub.py，
  # master 在默认端口 11311）。按程序名或 rosrmaster 泛杀会破坏 B 的 ROS 图。
  # 故本函数只做两件事，且都以"本实例唯一标识"为锚点：
  #   1) 按 launch 文件名（wave_gen_for_c.launch，C 专用、唯一）找到本实例 roslaunch
  #   2) 只杀它的直接子进程（本实例的 master + 生成节点）+ 它自己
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

# A 端启动自检：roslaunch 参数写错时 ssh 仍返回 0（nohup 吞掉了错误），
# 必须回查进程，否则会白等一整格。
wait_for_a_generator() {
  local timeout="${1:-60}" n=0
  while [ "$n" -lt "$timeout" ]; do
    # 以本实例唯一标识（launch 文件名）判定，避免把 B 的实例误当成本实例已就绪
    if ssh -o ConnectTimeout=8 "$A_SSH" \
        'pgrep -f "wave_gen_for_c\.launch" >/dev/null' 2>/dev/null; then
      return 0
    fi
    sleep 3
    n=$((n + 3))
  done
  return 1
}

# A 端起没起来？roslaunch 的 arg 拼错（如漏 `:=` 的冒号）会立即报错退出，
# 而 ssh 层看不到 —— 必须显式回查进程与日志，否则会白等一整格。
check_a_alive() {
  local out
  # 按本实例唯一标识（launch 文件名）计数：A 机上可能同时有 B 的生成节点，
  # 用程序名计数会把 B 的进程算进来，导致本实例启动失败却被误判为"已就绪"。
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
  # roslaunch 会在缺少 master 时自建，但显式管理更可控（且便于 cleanup 判断）
  if ! pgrep -f "[r]osmaster" >/dev/null 2>&1; then
    echo "[init] 启动 C 机 rosmaster..."
    nohup roscore > /tmp/roscore_r27.log 2>&1 &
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

# 全时段 CSV 记录：沿用第 2.6 轮的 rostopic echo -p 机制（本机录制）。
# 缺这一步会拿不到 probe_grid / probe_dir / grid_stats / timing 等 —— 后处理
# 的"集合谱 Hm0"完全依赖 probe_grid.csv。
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
    "params_hs_apod:/wave/params_hs_apod" \
    "params_hs_zc_cal:/wave/params_hs_zc_cal" \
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

# ---------- 链路健康检查 ----------
# csv logger 一旦启动就每 1s 写一行，但估计量要等窗口填满才有值（实测前约
# 130s 全为 nan）。故**不能**用行数判定"链路已通"，必须检查真值列是否出现
# 有限值，否则测量窗会被白白消耗在预热期。
wait_for_cloud() {
  local timeout="${1:-180}" n=0 rows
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
  echo " 第 2.7 轮：拟合域极缩（L=20/12 m）A→C 跨机实验"
  echo "================================================================"
  echo " 前缀基名 : $PREFIX_BASE"
  echo " A 机     : $A_SSH (独立 master :$A_MASTER_PORT)"
  echo " 探针半径 : $PROBE_R m   网格 ${PROBE_NX}×${PROBE_NY}"
  echo " 每格     : 收敛 ${CONVERGE}s + 测量 ${MEASURE}s + 收尾 ${TAIL}s"
  echo " 域尺寸   : $DOMAINS_STR  （密度恒定 6.25 点/m²）"
  echo " 工况     : $CONDS_STR"
  echo

  if ! ssh -o ConnectTimeout=8 "$A_SSH" 'true' 2>/dev/null; then
    echo "[致命] 无法 SSH 到 A 机 $A_SSH" >&2
    return 1
  fi
  echo "A 机连通 ✓"
  ensure_rosmaster

  echo "idx,cidx,hs,dir,L,n_points,prefix,converge_sec,measure_sec" > "$MANIFEST"

  local idx=0
  local n_conds n_doms
  n_conds=$(echo "$CONDS_STR" | wc -w)
  n_doms=$(echo "$DOMAINS_STR" | wc -w)
  local total=$((n_conds * n_doms))
  echo "计划 $total 格（$n_conds 工况 × $n_doms 域）"
  echo

  local cid=0
  for cond in $CONDS_STR; do
    cid=$((cid + 1))
    local hs dir
    hs="${cond%%:*}"
    dir="${cond##*:}"
    for L in $DOMAINS_STR; do
      idx=$((idx + 1))
      local npts x0 x1
      npts=$(density_npoints "$L")
      x0="$(python3 -c "print(-($L)/2.0)")"
      x1="$(python3 -c "print(($L)/2.0)")"
      CUR_PREFIX="${PREFIX_BASE}_c${cid}_L${L}"

      echo "-------------------------------------------------------------"
      echo "[$idx/$total] $CUR_PREFIX  Hs=$hs  dir=$dir  L=${L}m  n=$npts"
      echo "-------------------------------------------------------------"
      echo "$idx,$cid,$hs,$dir,$L,$npts,$CUR_PREFIX,$CONVERGE,$MEASURE" >> "$MANIFEST"

      # 1) 启动 A 机独立生成实例（含启动自检：失败则跳过本格，不白等）
      start_a_generator "$hs" "$dir" "$L" "$npts"
      echo "[$idx] A 机生成端启动中（log=$LAST_A_LOG）..."
      if wait_for_a_generator 90; then
        echo "[$idx] A 机生成进程确认 ✓"
      else
        echo "[$idx] ✗ A 机生成端未起来，跳过本格（后续可查 $LAST_A_LOG）"
        stop_a_generator
        continue
      fi
      sleep 10
      if ! check_a_alive; then
        echo "[$idx] ✗ 跳过本格（A 端启动失败）"
        continue
      fi

      # 2) 启动 C 机接收 + 重建 + 评估
      start_c_stack "$CUR_PREFIX" "$x0" "$x1"
      echo "[$idx] C 机重建栈已启动（PID $C_LAUNCH_PID）"
      # 等节点起来后再挂 CSV 记录器（与第 2.6 轮一致）
      sleep 30
      start_csv_recorders "$CUR_PREFIX"
      echo "[$idx] CSV 记录器已挂载（$(echo $CSV_PIDS | wc -w) 路）"

      # 3) 等点云真正流起来（真值列出现有限值）再进入计时窗。
      #    与第 2.6 轮时序对齐：第 2.6 轮重建端与生成端同 launch 起，分析窗
      #    取 [350,880]；此处 C 机栈启动时 A 机已在发数据，故同样取 900s/格。
      if wait_for_cloud 240; then
        echo "[$idx] 链路已通（真值已出现），进入测量窗（${RUN_SEC}s）"
      else
        echo "[$idx] ⚠ 240s 内未收到有效真值，链路可能异常（继续执行但数据可能无效）"
      fi

      # 4) 等待落盘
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

# 独立看门狗：兜底强杀（防止主进程被 SIGKILL 后残留 A 机生成端）
WATCHDOG_SEC=$(( $(echo "$CONDS_STR" | wc -w) * $(echo "$DOMAINS_STR" | wc -w) * SLOT_SEC + 900 ))
(
  sleep "$WATCHDOG_SEC"
  echo "[watchdog] 超时 ${WATCHDOG_SEC}s，强制清理" >&2
  pkill -9 -f "[w]ave_reconstruction" 2>/dev/null
  pkill -9 -f "[w]ave_pointcloud_udp" 2>/dev/null
  # ★ 只清本实例（见 stop_a_generator 的安全红线），绝不动 B 的 master/节点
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
