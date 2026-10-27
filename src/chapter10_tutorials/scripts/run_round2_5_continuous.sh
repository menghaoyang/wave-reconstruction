#!/usr/bin/env bash
# 第2.5轮实验：双峰（双 JONSWAP）谱下的 2.3 + 2.4 复现
#
# 轮次定位：
#   2.3 轮（Hs 0.5/4.0 × 5 向，10 段）与 2.4 轮（Hs 1.0/2.0/3.0 × 5 向，15 段）
#   均在**单峰** JONSWAP 下完成。本轮把生成端谱型换成**双峰双 JONSWAP**
#   （风浪峰 Tp1 + 涌浪峰 Tp2 = 1.35·Tp1，涌浪能量占比 35%），
#   用**完全相同的海况/方向/段长**重跑一遍，检验重建端在双峰谱下的性能：
#     - 波高 Hm0 / 零上跨 H1/3（双峰下瑞利假设与谱矩关系是否仍成立）
#     - 谱峰周期 Tp（双峰下谱峰检测是否仍锁定风浪主峰）
#     - 浪向（探针阵列时滞法在双峰下是否仍准确）
#     - 波致姿态（有效波数 k_eff 随谱形变化：单峰 1.747 → 双峰 1.527 × k_p）
#     - A 链瘦身（跳过逐探针 FFT）在双峰下的精度保持性
#
# 双峰谱定义（能量守恒）：
#   S(ω) = S_J(ω; Hs√(1-w), Tp1) + S_J(ω; Hs√w, Tp2)
#   Tp2 = 1.35·Tp1, w = 0.35   → ∫S dω = Hs²/16（总能量守恒）
#   等能量离散 N=10 自动按能量分配到两峰（实测各 5 个分量）
#   理论真值：Hm0 = Hs（精确）；Tp = Tp1 = 5.1·√Hs；k_eff/k_p = 1.5268
#
# 两次运行（与 2.3/2.4 一一对应）：
#   A 组（对应 2.3）：Hs=0.5 m×5 向 → 4.0 m×5 向，10×600 s + 9×60 s = 6540 s
#   B 组（对应 2.4）：Hs=1.0 m×5 向 → 2.0 → 3.0 m×5 向，15×600 s + 14×60 s = 9840 s
#   合计 16380 s ≈ 273 min ≈ 4.6 h
#
# 自动停止（沿用 2.4 轮 v2 加固结构）：
#   主流程封装在 main() 内（bash 先完整解析函数体，运行期间编辑文件不破坏执行），
#   trap 统一清理（正常/出错/Ctrl-C/kill 均走 cleanup），独立看门狗兜底强杀。
#
# 用法：setsid bash run_round2_5_continuous.sh > /tmp/round25_main.log 2>&1 < /dev/null &
set -euo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

OUT=/home/ouc/catkin_ws/wave_eval
BAG_DIR=/home/ouc/catkin_ws/wave_bags
TS="$(date +%Y%m%d_%H%M%S)"
PREFIX_A="${PREFIX_A:-round25a_${TS}}"
PREFIX_B="${PREFIX_B:-round25b_${TS}}"

# ── 双峰谱参数 ──
BIMODAL_ENABLE="${BIMODAL_ENABLE:-true}"
BIMODAL_TP_RATIO="${BIMODAL_TP_RATIO:-1.35}"
BIMODAL_FRAC="${BIMODAL_FRAC:-0.35}"

# ── A 组（对应 2.3 轮）──
SCHED_A="${SCHED_A:-0.5,0.5,0.5,0.5,0.5,4.0,4.0,4.0,4.0,4.0}"
DIRS_A="${DIRS_A:-5,45,90,135,175,5,45,90,135,175}"
NSEG_A="${NSEG_A:-10}"
# ── B 组（对应 2.4 轮）──
SCHED_B="${SCHED_B:-1.0,1.0,1.0,1.0,1.0,2.0,2.0,2.0,2.0,2.0,3.0,3.0,3.0,3.0,3.0}"
DIRS_B="${DIRS_B:-5,45,90,135,175,5,45,90,135,175,5,45,90,135,175}"
NSEG_B="${NSEG_B:-15}"

DUR="${DUR:-600}"
TRANS="${TRANS:-60}"
N_POINTS="${N_POINTS:-2500}"
SKIP="${SKIP:-300}"

SEC_A=$((NSEG_A * DUR + (NSEG_A - 1) * TRANS))
SEC_B=$((NSEG_B * DUR + (NSEG_B - 1) * TRANS))
TOTAL_SEC=$((SEC_A + 120 + SEC_B + 120))
SCHEDULE_SEC=$((TOTAL_SEC + 180))

LAUNCH_PID=""
WATCHDOG_PID=""
MAIN_PID=$$
CUR_PREFIX=""

cleanup() {
  local rc=$?
  set +e
  trap - EXIT INT TERM HUP
  [ -n "$WATCHDOG_PID" ] && kill "$WATCHDOG_PID" 2>/dev/null
  echo
  echo "[cleanup] 停止实验（退出码 $rc）..."
  pkill -f "record_segments.sh" 2>/dev/null
  pkill -f "rosbag record -O $BAG_DIR/" 2>/dev/null
  pkill -f "rostopic echo -p /wave" 2>/dev/null
  if [ -n "$LAUNCH_PID" ]; then
    kill -INT "$LAUNCH_PID" 2>/dev/null
    sleep 5
  fi
  pkill -9 -f "wave_reconstruction.py" 2>/dev/null
  pkill -9 -f "wave_irregular_publisher" 2>/dev/null
  pkill -9 -f "wave_reconstruction_eval" 2>/dev/null
  pkill -9 -f "wave_reconstruction_csv_logger" 2>/dev/null
  pkill -9 -f "roslaunch chapter10_tutorials wave_jonswap_seastate_eval" 2>/dev/null
  pkill -9 -f "rosmaster --core" 2>/dev/null
  pkill -9 -f "spectrum_splitter.py" 2>/dev/null
  sleep 2
  echo "[cleanup] 残留: $(pgrep -cf 'wave_reconstruction|wave_irregular_publisher|roslaunch chapter10|rosmaster --core' 2>/dev/null || echo 0)"
  echo
  echo "=== 第2.5轮结束 ==="
  echo "数据：$OUT/${PREFIX_A}*  $OUT/${PREFIX_B}*"
  echo "bag： $BAG_DIR/${PREFIX_A}_seg*.bag  $BAG_DIR/${PREFIX_B}_seg*.bag"
  echo "后处理： bash scripts/postprocess_round25.sh"
  exit "$rc"
}

ensure_bridge() {
  if ! pgrep -f "foxglove_bridge" > /dev/null 2>&1; then
    echo "[foxglove] 启动 bridge (ws://localhost:8765, buf=200MB)"
    nohup rosrun foxglove_bridge foxglove_bridge \
      _send_buffer_limit:=200000000 _num_threads:=4 \
      _min_qos_depth:=1 _max_qos_depth:=10 \
      > /tmp/${TS}_foxglove.log 2>&1 &
    sleep 3
  else
    echo "[foxglove] bridge 已在运行，复用"
  fi
}

start_watchdog() {
  (
    sleep $((SCHEDULE_SEC + 60))
    echo "[watchdog] 主流程未按时结束，强制收尾"
    kill -TERM "$MAIN_PID" 2>/dev/null
    sleep 30
    echo "[watchdog] 强杀"
    pkill -9 -f "wave_reconstruction.py|wave_irregular_publisher" 2>/dev/null
    pkill -9 -f "wave_reconstruction_eval|wave_reconstruction_csv_logger" 2>/dev/null
    pkill -9 -f "rosbag record -O $BAG_DIR/" 2>/dev/null
    pkill -9 -f "rostopic echo -p /wave" 2>/dev/null
    pkill -9 -f "roslaunch chapter10_tutorials wave_jonswap_seastate_eval" 2>/dev/null
    pkill -9 -f "rosmaster --core" 2>/dev/null
  ) &
  WATCHDOG_PID=$!
}

# 运行一组（$1=prefix $2=schedule $3=dirs $4=nseg $5=时长秒 $6=标签）
run_group() {
  local prefix="$1" sched="$2" dirs="$3" nseg="$4" secs="$5" tag="$6"
  CUR_PREFIX="$prefix"
  echo
  echo "──────────────────────────────────────────────"
  echo "▶ $tag  prefix=$prefix  ${nseg} 段  预计 ${secs}s"
  echo "  海况：$sched"
  echo "  方向：$dirs"
  echo "──────────────────────────────────────────────"

  cd "$OUT"
  roslaunch chapter10_tutorials wave_jonswap_seastate_eval.launch \
    csv_prefix:="$prefix" \
    length_x:=50.0 width_y:=50.0 \
    x_min:=1.0 x_max:=50.0 \
    n_points:=$N_POINTS \
    probe_grid_nx:=12 probe_grid_ny:=12 \
    jonswap_equal_energy:=true \
    jonswap_n_components:=10 \
    jonswap_bimodal_enable:=$BIMODAL_ENABLE \
    jonswap_bimodal_tp_ratio:=$BIMODAL_TP_RATIO \
    jonswap_bimodal_frac:=$BIMODAL_FRAC \
    sea_state_schedule:="$sched" \
    sea_state_dir_list:="$dirs" \
    sea_state_duration:=$DUR transition_duration:=$TRANS \
    jonswap_dir_deg:=5.0 \
    rot_from_wave_enable:=true \
    foxglove_enable:=false \
    rviz_enable:=false \
    > /tmp/${prefix}_launch.log 2>&1 &
  LAUNCH_PID=$!
  sleep 30

  ensure_bridge

  # 谱拆分常驻节点（波浪谱面板 XY 作图所需）
  pkill -f "spectrum_splitter.py" 2>/dev/null || true
  sleep 1
  nohup python3 /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/spectrum_splitter.py \
    --fmax 0.6 > /tmp/${prefix}_splitter.log 2>&1 &
  sleep 2

  # 全时段 CSV 记录（新增 /wave/params_gen：供后处理解析真实离散分量算 k_eff）
  local pids=""
  for spec in \
    "probe_dir:/wave/probe_dir" \
    "probe_grid:/wave/probe_grid_params" \
    "grad_dir:/wave/grad_dir" \
    "params_sig:/wave/params_sig" \
    "grid_stats:/wave/grid_stats" \
    "probe_grid_spectrum:/wave/probe_grid_spectrum" \
    "timing:/wave/reconstruction_timing" \
    "rot_angles:/wave/rot_angles" \
    "heave:/wave/heave" \
    "params_gen:/wave/params_gen" \
    "params_zc:/wave/params_zc" \
    "summary_gen:/wave/summary_gen" ; do
    local name="${spec%%:*}" topic="${spec#*:}"
    rostopic echo -p "$topic" > "${prefix}_${name}.csv" 2>/dev/null &
    pids="$pids $!"
  done

  # 逐工况分段录制
  nohup bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/record_segments.sh \
    "$prefix" "$sched" "$dirs" 1 "$DUR" "$TRANS" "$SKIP" \
    > /tmp/${prefix}_records.log 2>&1 &

  echo "  roslaunch PID=$LAUNCH_PID，运行 ${secs}s..."
  sleep "$secs" &
  wait $!
  echo "▷ $tag 计时结束，停止本轮"
  pkill -f "record_segments.sh" 2>/dev/null || true
  pkill -f "rosbag record -O $BAG_DIR/${prefix}" 2>/dev/null || true
  pkill -f "rostopic echo -p /wave" 2>/dev/null || true
  kill -INT "$LAUNCH_PID" 2>/dev/null || true
  sleep 8
  pkill -9 -f "wave_reconstruction.py|wave_irregular_publisher" 2>/dev/null || true
  pkill -9 -f "wave_reconstruction_eval|wave_reconstruction_csv_logger" 2>/dev/null || true
  pkill -9 -f "roslaunch chapter10_tutorials wave_jonswap_seastate_eval" 2>/dev/null || true
  pkill -9 -f "rosmaster --core" 2>/dev/null || true
  LAUNCH_PID=""
  sleep 5
}

main() {
  echo "=== 第2.5轮实验（双峰双 JONSWAP）==="
  echo "谱型：Tp2 = ${BIMODAL_TP_RATIO}·Tp1，涌浪能量占比 ${BIMODAL_FRAC}（enable=${BIMODAL_ENABLE}）"
  echo "A 组（对应 2.3）：${NSEG_A} 段  ${SEC_A}s"
  echo "B 组（对应 2.4）：${NSEG_B} 段  ${SEC_B}s"
  echo "合计 ${TOTAL_SEC}s ≈ $(( TOTAL_SEC / 60 )) 分钟"
  echo "到时（${SCHEDULE_SEC}s）自动停止"
  mkdir -p "$OUT" "$BAG_DIR"

  start_watchdog
  run_group "$PREFIX_A" "$SCHED_A" "$DIRS_A" "$NSEG_A" "$SEC_A" "A组(2.3配置)"
  run_group "$PREFIX_B" "$SCHED_B" "$DIRS_B" "$NSEG_B" "$SEC_B" "B组(2.4配置)"
  echo "[main] 两组均完成"
}

trap 'cleanup' EXIT INT TERM HUP
main "$@"
