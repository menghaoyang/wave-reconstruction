#!/usr/bin/env bash
# 第2.4轮连续实验：15 工况一次连续调度（升海况顺序）+ 逐工况自动录屏 + 到时自动停止
#
# 轮次定位：
#   第2.3轮已验证性能修复（帧率 0.50→2.54 Hz）与升海况顺序的有效性。
#   本轮把海况区间移到中等波浪（1.0 / 2.0 / 3.0 m × 5 向 = 15 工况），
#   覆盖 2.3 轮（0.5/4.0 m）未涉及的中段，同时验证：
#     - 中等海况下探针法与集合谱的性能
#     - 波致姿态（横摇/纵摇/垂荡）可视化
#
# 配置：
#   生成端 JONSWAP γ=3.3 N=10 等能量离散，Tp = 5.1·√Hs
#   波场 50×50 m，均匀采样 2500 点/帧 @10 Hz，背波面 15%，x∈[1, 50] m
#   海况 升序：Hs=1.0 m×5 向 → 2.0 m×5 向 → 3.0 m×5 向（每档同向序 5/45/90/135/175°）
#   段长 每段 600 s + 60 s 过渡；共 15×600 + 14×60 = 9840 s ≈ 164 min
#   重建端 12×12=144 探针（分位边界、半径 2 m）：零上跨（H1/3/Tp_zc/Tm）、
#          集合谱 Hm0/Tp（A 链瘦身）、阵列测向（自适应基线≤0.45λp）、梯度张量浪向（对照）
#   姿态   波致响应（船位波面解析解）：/wave/rot_angles [roll,pitch,yaw]、/wave/heave
#
# 可视化：实验 launch 内 foxglove_enable:=false（内置 nodelet 版曾崩溃），
#         bridge 由本脚本 ensure_bridge 启动（大发送缓冲，避免低频话题被丢）
#
# 自动停止（v2）：
#   主流程全部包在 main() 内 —— bash 会先把整个函数体解析完再执行，
#   因此**运行期间编辑本文件不会破坏执行**（v1 曾因此漏掉清理段、生成端空转 2h50m）。
#   另有独立看门狗进程，到点先 TERM 主进程触发 cleanup，若 30 s 后仍未退出则直接强杀。
#   任何退出路径（正常 / 出错 / Ctrl-C / kill）都经 trap 走统一的 cleanup()。
#
# 用法：bash run_round2_4_continuous.sh            # 前台
#       setsid bash run_round2_4_continuous.sh &   # 后台（脱离终端，推荐）
set -euo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

OUT=/home/ouc/catkin_ws/wave_eval
BAG_DIR=/home/ouc/catkin_ws/wave_bags
PREFIX="${PREFIX:-round24_$(date +%Y%m%d_%H%M%S)}"
SCHEDULE="${SCHEDULE:-1.0,1.0,1.0,1.0,1.0,2.0,2.0,2.0,2.0,2.0,3.0,3.0,3.0,3.0,3.0}"
DIRS="${DIRS:-5,45,90,135,175,5,45,90,135,175,5,45,90,135,175}"
DUR="${DUR:-600}"
TRANS="${TRANS:-60}"
N_POINTS="${N_POINTS:-2500}"
N_SEG="${N_SEG:-15}"
SKIP="${SKIP:-300}"
TOTAL_SEC=$((N_SEG * DUR + (N_SEG - 1) * TRANS))
SCHEDULE_SEC=$((TOTAL_SEC + 120))   # 实验时长 + 120 s 余量

LAUNCH_PID=""
WATCHDOG_PID=""
MAIN_PID=$$

# ────────────────────────────────────────────────────────────────
# cleanup：唯一退出路径。停录制 → 停 CSV → 关 roslaunch → 兜底强杀
# ────────────────────────────────────────────────────────────────
cleanup() {
  local rc=$?
  set +e
  trap - EXIT INT TERM HUP
  [ -n "$WATCHDOG_PID" ] && kill "$WATCHDOG_PID" 2>/dev/null

  echo
  echo "[cleanup] 正在停止实验（退出码 $rc）..."

  # 1) 分段录制：先停驱动脚本，再停其 rosbag record 子进程
  pkill -f "record_segments.sh" 2>/dev/null
  pkill -f "rosbag record -O $BAG_DIR/${PREFIX}" 2>/dev/null

  # 2) 全时段 CSV 记录
  pkill -f "rostopic echo -p /wave" 2>/dev/null

  # 3) roslaunch（会连带停止重建/生成/eval/logger 与 rosmaster）
  if [ -n "$LAUNCH_PID" ]; then
    kill -INT "$LAUNCH_PID" 2>/dev/null
    sleep 5
  fi

  # 4) 兜底强杀：防个别节点不响应 INT（v1 就卡在这一步没执行）
  pkill -9 -f "wave_reconstruction.py" 2>/dev/null
  pkill -9 -f "wave_irregular_publisher" 2>/dev/null
  pkill -9 -f "wave_reconstruction_eval" 2>/dev/null
  pkill -9 -f "wave_reconstruction_csv_logger" 2>/dev/null
  pkill -9 -f "roslaunch chapter10_tutorials wave_jonswap_seastate_eval" 2>/dev/null
  pkill -9 -f "rosmaster --core" 2>/dev/null
  pkill -9 -f "rosbag record -O $BAG_DIR/${PREFIX}" 2>/dev/null
  pkill -9 -f "spectrum_splitter.py" 2>/dev/null
  sleep 2

  local left
  left=$(pgrep -cf "wave_reconstruction|wave_irregular_publisher|roslaunch chapter10|rosmaster --core|rosbag record -O $BAG_DIR/${PREFIX}" 2>/dev/null || true)
  echo "[cleanup] 残留实验进程数: ${left:-0}"
  echo
  echo "=== 第2.4轮结束，数据在 $OUT/${PREFIX}* ==="
  echo "bag:    $BAG_DIR/${PREFIX}_seg*.bag"
  echo "后处理： cd /home/ouc/catkin_ws/src/chapter10_tutorials && PREFIX=$PREFIX python3 scripts/postprocess_round24.py"
  echo "视频：   cd /home/ouc/catkin_ws/src/chapter10_tutorials && bash scripts/render_round23_videos.sh $PREFIX 3 10"
  exit "$rc"
}

ensure_bridge() {
  if ! pgrep -f "foxglove_bridge" > /dev/null 2>&1; then
    echo "[foxglove] 启动 standalone bridge (ws://localhost:8765, send_buffer_limit=200MB)"
    nohup rosrun foxglove_bridge foxglove_bridge \
      _send_buffer_limit:=200000000 _num_threads:=4 \
      _min_qos_depth:=1 _max_qos_depth:=10 \
      > /tmp/${PREFIX}_foxglove.log 2>&1 &
    sleep 3
  else
    echo "[foxglove] 已有 bridge 在运行，复用"
  fi
}

# 独立看门狗：不依赖主流程是否走到结尾，到点强制收尾。
# 比主计时晚 60 s 触发，正常结束时主流程已自行清理（退出码 0），
# 看门狗仅在主流程卡死/被意外中断时兜底。
start_watchdog() {
  (
    sleep $((SCHEDULE_SEC + 60))
    echo "[watchdog] 主流程未按时结束，强制收尾"
    kill -TERM "$MAIN_PID" 2>/dev/null
    sleep 30
    echo "[watchdog] 主进程未退出，直接强杀"
    pkill -9 -f "wave_reconstruction.py" 2>/dev/null
    pkill -9 -f "wave_irregular_publisher" 2>/dev/null
    pkill -9 -f "wave_reconstruction_eval" 2>/dev/null
    pkill -9 -f "wave_reconstruction_csv_logger" 2>/dev/null
    pkill -9 -f "rosbag record -O $BAG_DIR/${PREFIX}" 2>/dev/null
    pkill -9 -f "rostopic echo -p /wave" 2>/dev/null
    pkill -9 -f "roslaunch chapter10_tutorials wave_jonswap_seastate_eval" 2>/dev/null
    pkill -9 -f "rosmaster --core" 2>/dev/null
  ) &
  WATCHDOG_PID=$!
}

main() {
  echo "=== 第2.4轮连续实验 $PREFIX ==="
  echo "15 段（${DUR}s + ${TRANS}s 过渡），总时长 ${TOTAL_SEC}s ≈ $(( TOTAL_SEC / 60 )) 分钟"
  echo "顺序：Hs1.0×5向 → Hs2.0×5向 → Hs3.0×5向（升海况，避免残波污染）"
  echo "波场：50×50 m，${N_POINTS} 点/帧 @10 Hz；姿态：波致响应公开话题"
  echo "到时（${SCHEDULE_SEC}s）自动停止"
  echo

  mkdir -p "$OUT" "$BAG_DIR"
  cd "$OUT"

  roslaunch chapter10_tutorials wave_jonswap_seastate_eval.launch \
    csv_prefix:="$PREFIX" \
    length_x:=50.0 width_y:=50.0 \
    x_min:=1.0 x_max:=50.0 \
    n_points:=$N_POINTS \
    probe_grid_nx:=12 probe_grid_ny:=12 \
    jonswap_equal_energy:=true \
    jonswap_n_components:=10 \
    sea_state_schedule:="$SCHEDULE" \
    sea_state_dir_list:="$DIRS" \
    sea_state_duration:=$DUR transition_duration:=$TRANS \
    jonswap_dir_deg:=5.0 \
    rot_from_wave_enable:=true \
    foxglove_enable:=false \
    rviz_enable:=false \
    > /tmp/${PREFIX}_launch.log 2>&1 &
  LAUNCH_PID=$!
  sleep 30

  ensure_bridge

  # 谱拆分常驻节点：把 /wave/probe_grid_spectrum 拆成 PSD + 频率网格，
  # 供 Foxglove 波浪谱面板做 XY 作图（缺 freq 话题则该面板无数据）。
  # 每轮 roslaunch 会重启 rosmaster，旧 splitter 不会自动重注册，必须重启。
  pkill -f "spectrum_splitter.py" 2>/dev/null || true
  sleep 1
  echo "[spectrum] 启动 spectrum_splitter"
  nohup python3 /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/spectrum_splitter.py \
    --fmax 0.6 > /tmp/${PREFIX}_splitter.log 2>&1 &
  sleep 2

  # 全时段 CSV 记录（与分段 bag 并行）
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
    "heave:/wave/heave" ; do
    local name="${spec%%:*}" topic="${spec#*:}"
    rostopic echo -p "$topic" > "${PREFIX}_${name}.csv" 2>/dev/null &
    pids="$pids $!"
  done
  echo "记录进程:$pids"

  # 逐工况分段录屏（后台，从第 1 段开始）
  echo "[record] 启动分段录制（含 seg01）"
  nohup bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/record_segments.sh \
    "$PREFIX" "$SCHEDULE" "$DIRS" 1 "$DUR" "$TRANS" "$SKIP" \
    > /tmp/${PREFIX}_records.log 2>&1 &
  echo "[record] 录制进程 PID=$!  日志 /tmp/${PREFIX}_records.log"

  start_watchdog
  echo "roslaunch PID=$LAUNCH_PID  看门狗 PID=$WATCHDOG_PID"
  echo "预计运行 ${SCHEDULE_SEC}s，到时自动停止并清理..."

  # 可被信号打断的等待（便于 INT/TERM 时立即进入 cleanup）
  sleep "$SCHEDULE_SEC" &
  wait $!
  echo "[main] 计时结束，进入清理"
}

# 代码已整体解析完毕后才会执行 main，故运行期间编辑本文件不影响执行
trap 'cleanup' EXIT INT TERM HUP
main "$@"
