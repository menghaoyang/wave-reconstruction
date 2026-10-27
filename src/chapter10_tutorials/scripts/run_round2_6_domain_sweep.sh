#!/usr/bin/env bash
# 第2.6轮：拟合域边界实验（Ochi-Hubble 双峰谱）
#
# 目标：把拟合域（= 点云生成场尺寸 = 探针阵列覆盖范围）从 50×50 m 缩到 30×30 m，
#       量化"域尺寸 → 精度"与"域尺寸 → 速度"两条曲线，判定失效是渐变还是有阈值。
#
# 谱型：Ochi-Hubble 双峰，S(ω)=S_OH(ω;Hs√(1-w2),Tp1,λ1)+S_OH(ω;Hs√w2,Tp2,λ2)
#       λ1=1.5 λ2=3.0 τ=Tp2/Tp1=2.0 w2=0.35（真双峰，谷深 0.75）
#
# 实验矩阵：7 工况 × 5 域 × 2 密度方案；因 L=50 的面积缩放 == 固定 2500 点，
#           该格两方案共用 ⇒ 实际 7×(5+4) = 63 格
#   主序列（密度恒定 1 点/m²）：L=50/45/40/35/30，n=round(2500·(L/50)²)
#   对照组（固定 2500 点）    ：L=45/40/35/30，n=2500
#
# 每格：收敛 300 s（探针 300 s 滑窗填满）+ 测量 600 s + 收尾 40 s ≈ 940 s
# 总计 ≈ 16.5 h
#
# 自动停止：主流程封装进 main()（bash 先完整解析函数体，运行期编辑脚本不破坏执行）
#           + trap 统一清理 + 独立看门狗兜底强杀。
#
# 用法：setsid bash run_round2_6_domain_sweep.sh > /tmp/round26_main.log 2>&1 < /dev/null &
set -euo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

OUT=/home/ouc/catkin_ws/wave_eval
TS="$(date +%Y%m%d_%H%M%S)"
PREFIX_BASE="${PREFIX_BASE:-r26_${TS}}"

# ── 谱型参数（Ochi-Hubble 双峰）──
OCHI_L1="${OCHI_L1:-1.5}"
OCHI_L2="${OCHI_L2:-3.0}"
OCHI_RATIO="${OCHI_RATIO:-2.0}"
OCHI_FRAC2="${OCHI_FRAC2:-0.35}"
N_COMP="${N_COMP:-10}"

# ── 时序 ──
CONVERGE="${CONVERGE:-300}"     # 收敛窗（ZC 300 s 滑窗填满）
MEASURE="${MEASURE:-600}"       # 测量窗
TAIL="${TAIL:-40}"              # 收尾
RUN_SEC=$((CONVERGE + MEASURE))
SLOT_SEC=$((RUN_SEC + TAIL))

# ── 域尺寸与点数 ──
L_MAIN=(${L_MAIN_STR:-50 45 40 35 30})   # 主序列：面积缩放（密度恒定）
L_FIX=(${L_FIX_STR:-45 40 35 30})        # 对照组：固定 2500 点
N_REF="${N_REF:-2500}"          # 50×50 基准点数
PROBE_NX="${PROBE_NX:-12}"
PROBE_NY="${PROBE_NY:-12}"

# ── 工况：Hs,方向 ──
if [ -n "${CONDS_STR:-}" ]; then
  IFS=';' read -r -a CONDS <<< "$CONDS_STR"
else
  CONDS=(
    "4.0 5"    # 1
    "4.0 45"   # 2
    "4.0 90"   # 3
    "0.5 45"   # 4
    "1.0 45"   # 5
    "2.0 45"   # 6
    "3.0 45"   # 7
  )
fi

N_RUNS=$(( ${#CONDS[@]} * ( ${#L_MAIN[@]} + ${#L_FIX[@]} ) ))
TOTAL_SEC=$(( N_RUNS * SLOT_SEC ))

LAUNCH_PID=""
WATCHDOG_PID=""
MAIN_PID=$$
MANIFEST="$OUT/${PREFIX_BASE}_manifest.csv"

cleanup() {
  local rc=$?
  set +e
  trap - EXIT INT TERM HUP
  [ -n "$WATCHDOG_PID" ] && kill "$WATCHDOG_PID" 2>/dev/null
  echo
  echo "[cleanup] 停止实验（退出码 $rc）..."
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
  echo "=== 第2.6轮结束 ==="
  echo "数据：$OUT/${PREFIX_BASE}_*"
  echo "清单：$MANIFEST"
  echo "后处理：bash scripts/postprocess_round26.sh $PREFIX_BASE"
  exit "$rc"
}

ensure_bridge() {
  if ! pgrep -f "foxglove_bridge" > /dev/null 2>&1; then
    nohup rosrun foxglove_bridge foxglove_bridge \
      _send_buffer_limit:=200000000 _num_threads:=4 \
      _min_qos_depth:=1 _max_qos_depth:=10 \
      > /tmp/${PREFIX_BASE}_foxglove.log 2>&1 &
    sleep 3
  fi
}

start_watchdog() {
  (
    sleep $((TOTAL_SEC + 600))
    echo "[watchdog] 主流程未按时结束，强制收尾"
    kill -TERM "$MAIN_PID" 2>/dev/null
    sleep 30
    echo "[watchdog] 强杀"
    pkill -9 -f "wave_reconstruction.py|wave_irregular_publisher" 2>/dev/null
    pkill -9 -f "wave_reconstruction_eval|wave_reconstruction_csv_logger" 2>/dev/null
    pkill -9 -f "rostopic echo -p /wave" 2>/dev/null
    pkill -9 -f "roslaunch chapter10_tutorials wave_jonswap_seastate_eval" 2>/dev/null
    pkill -9 -f "rosmaster --core" 2>/dev/null
  ) &
  WATCHDOG_PID=$!
}

# 跑一格：$1=格子序号 $2=工况序号 $3=Hs $4=方向 $5=域尺寸 $6=方案(area|fix) $7=点数
run_slot() {
  local idx="$1" cidx="$2" hs="$3" dir="$4" L="$5" scheme="$6" npts="$7"
  local prefix="${PREFIX_BASE}_c${cidx}_${scheme}_L${L}"

  echo
  echo "────────────────────────────────────────────────"
  echo "▶ [$idx/$N_RUNS] 工况$cidx (Hs=$hs dir=$dir)  域 ${L}×${L} m  ${scheme}  n_points=$npts"
  echo "────────────────────────────────────────────────"

  cd "$OUT"
  # 海况调度：两条相同条目 + 段长 > 运行时长 ⇒ 全程恒定，不触发过渡
  roslaunch chapter10_tutorials wave_jonswap_seastate_eval.launch \
    csv_prefix:="$prefix" \
    length_x:="$L" width_y:="$L" \
    x_min:=1.0 x_max:="$L" \
    n_points:="$npts" \
    probe_grid_nx:=$PROBE_NX probe_grid_ny:=$PROBE_NY \
    ochi_enable:=true \
    ochi_lambda1:=$OCHI_L1 ochi_lambda2:=$OCHI_L2 \
    ochi_tp_ratio:=$OCHI_RATIO ochi_frac2:=$OCHI_FRAC2 \
    ochi_n_components:=$N_COMP \
    ochi_equal_energy:=true ochi_bimodal_enable:=true \
    sea_state_schedule:="$hs,$hs" \
    sea_state_dir_list:="$dir,$dir" \
    sea_state_duration:=2000 transition_duration:=10 \
    jonswap_dir_deg:=$dir \
    rot_from_wave_enable:=true \
    foxglove_enable:=false rviz_enable:=false \
    > /tmp/${prefix}_launch.log 2>&1 &
  LAUNCH_PID=$!

  # 等节点起来
  sleep 30
  ensure_bridge

  # 谱拆分（波浪谱面板 XY 作图用）
  pkill -f "spectrum_splitter.py" 2>/dev/null || true
  sleep 1
  nohup python3 /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/spectrum_splitter.py \
    --fmax 0.6 > /tmp/${prefix}_splitter.log 2>&1 &
  sleep 2

  # 全时段 CSV 记录
  local pids=""
  for spec in \
    "probe_dir:/wave/probe_dir" \
    "probe_grid:/wave/probe_grid_params" \
    "grad_dir:/wave/grad_dir" \
    "params_sig:/wave/params_sig" \
    "params_hs_std:/wave/params_hs_std" \
    "params_hs_ts:/wave/params_hs_ts" \
    "grid_stats:/wave/grid_stats" \
    "probe_grid_spectrum:/wave/probe_grid_spectrum" \
    "timing:/wave/reconstruction_timing" \
    "params_gen:/wave/params_gen" ; do
    local name="${spec%%:*}" topic="${spec#*:}"
    rostopic echo -p "$topic" > "${prefix}_${name}.csv" 2>/dev/null &
    pids="$pids $!"
  done

  echo "  roslaunch PID=$LAUNCH_PID，运行 ${RUN_SEC}s（收敛 ${CONVERGE}s + 测量 ${MEASURE}s）"
  sleep "$RUN_SEC" &
  wait $!

  # 停本格
  pkill -f "rostopic echo -p /wave" 2>/dev/null || true
  kill -INT "$LAUNCH_PID" 2>/dev/null || true
  sleep 6
  pkill -9 -f "wave_reconstruction.py|wave_irregular_publisher" 2>/dev/null || true
  pkill -9 -f "wave_reconstruction_eval|wave_reconstruction_csv_logger" 2>/dev/null || true
  pkill -9 -f "roslaunch chapter10_tutorials wave_jonswap_seastate_eval" 2>/dev/null || true
  pkill -9 -f "rosmaster --core" 2>/dev/null || true
  LAUNCH_PID=""

  # 写清单
  echo "${idx},${cidx},${hs},${dir},${L},${scheme},${npts},${prefix},${CONVERGE},${MEASURE}" >> "$MANIFEST"
  sleep 6
}

main() {
  echo "=== 第2.6轮 拟合域边界实验（Ochi-Hubble 双峰谱）==="
  echo "谱型：λ1=$OCHI_L1 λ2=$OCHI_L2 τ=$OCHI_RATIO w2=$OCHI_FRAC2 N=$N_COMP"
  echo "矩阵：${#CONDS[@]} 工况 × (主序列 ${#L_MAIN[@]} 档 + 对照 ${#L_FIX[@]} 档) = $N_RUNS 格"
  echo "每格：收敛 ${CONVERGE}s + 测量 ${MEASURE}s = ${RUN_SEC}s"
  echo "总计：${TOTAL_SEC}s ≈ $(( TOTAL_SEC / 3600 )) h $(( (TOTAL_SEC % 3600) / 60 )) min"
  echo "前缀：$PREFIX_BASE"
  echo "清单：$MANIFEST"

  mkdir -p "$OUT"
  echo "idx,cidx,hs,dir,L,scheme,n_points,prefix,converge_sec,measure_sec" > "$MANIFEST"

  start_watchdog

  local idx=0 cidx=0 hs="" dir="" L="" npts=""
  for c in "${CONDS[@]}"; do
    hs="${c%% *}"; dir="${c##* }"
    cidx=$(( cidx + 1 ))
    for L in "${L_MAIN[@]}"; do
      idx=$(( idx + 1 ))
      npts=$(python3 -c "print(max(50, int(round(${N_REF}*(${L}/50.0)**2))))")
      run_slot "$idx" "$cidx" "$hs" "$dir" "$L" "area" "$npts"
    done
    for L in "${L_FIX[@]}"; do
      idx=$(( idx + 1 ))
      run_slot "$idx" "$cidx" "$hs" "$dir" "$L" "fix" "$N_REF"
    done
  done
  echo "[main] 全部 $N_RUNS 格完成"
}

trap 'cleanup' EXIT INT TERM HUP
main "$@"
