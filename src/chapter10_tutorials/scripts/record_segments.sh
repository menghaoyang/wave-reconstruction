#!/usr/bin/env bash
# 通用「分工况分段录制」：按 660s 段边界为每个海况工况录一个 rosbag。
#
# 用法：
#   bash record_segments.sh <csv_prefix> <hs_list> <dir_list> [start_seg] [dur] [trans] [skip]
#   例（第2.4轮，15 段）：
#     bash record_segments.sh round24_20261013_120000 \
#          "1.0,1.0,1.0,1.0,1.0,2.0,2.0,2.0,2.0,2.0,3.0,3.0,3.0,3.0,3.0" \
#          "5,45,90,135,175,5,45,90,135,175,5,45,90,135,175" 1 600 60 300
#
# 说明：
#   - 时间基准取 series.csv 首行 t_sec（实验实际启动时刻）
#   - 只录稳态窗 [seg_start+skip, seg_start+dur)，跳过收敛期，减小体积
#   - 输出 <bag_dir>/<prefix>_segNN_Hs{X}m_dir{Y}deg.bag
#   - 录制话题含 /wave/probe_grid_spec_psd（波浪谱面板需要）与 /wave/heave、/wave/rot_angles
set -uo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

PREFIX="${1:?用法: $0 <prefix> <hs_list> <dir_list> [start_seg] [dur] [trans] [skip]}"
HS_LIST_ARG="${2:?缺 hs_list（逗号分隔）}"
DIR_LIST_ARG="${3:?缺 dir_list（逗号分隔）}"
START_SEG="${4:-1}"
DUR="${5:-600}"
TRANS="${6:-60}"
SKIP="${7:-300}"

HS_LIST="${HS_LIST_ARG//,/ }"
DIR_LIST="${DIR_LIST_ARG//,/ }"
N_SEG=$(echo "$HS_LIST" | wc -w)
CYC=$((DUR + TRANS))

EVAL_DIR=/home/ouc/catkin_ws/wave_eval
BAG_DIR=/home/ouc/catkin_ws/wave_bags

TOPICS=(
  /livox/lidar
  /wave/rot_angles
  /wave/heave
  /wave/summary_gen
  /wave/params_zc
  /wave/params_sig
  /wave/params_hs_std
  /wave/params_hs_ts
  /wave/params_hs_apod
  /wave/params_hs_zc_cal
  /wave/params_hs_tdsig
  /wave/params_tp_dual
  /wave/probe_grid_params
  /wave/probe_grid_spectrum
  /wave/probe_grid_spec_psd
  /wave/probe_dir
  /wave/grad_dir
  /wave/grid_stats
)

SERIES="$EVAL_DIR/${PREFIX}_series.csv"
[ -f "$SERIES" ] || { echo "找不到 $SERIES（实验是否已启动？）"; exit 1; }
T0=$(python3 -c "
import csv
with open('$SERIES') as f:
    print(next(csv.DictReader(f))['t_sec'])
")
echo "实验起点 t0=$T0  段数=$N_SEG  段长=${CYC}s  稳态窗跳过=${SKIP}s"
mkdir -p "$BAG_DIR"

hs_of() { echo "$HS_LIST" | cut -d' ' -f$1; }
dir_of() { echo "$DIR_LIST" | cut -d' ' -f$1; }

for seg in $(seq "$START_SEG" "$N_SEG"); do
  idx=$((seg - 1))
  rec_start=$(python3 -c "print($T0 + $idx*$CYC + $SKIP)")
  seg_end=$(python3 -c "print($T0 + $idx*$CYC + $DUR)")
  hs=$(hs_of "$seg"); dr=$(dir_of "$seg")
  name=$(printf "seg%02d_Hs%sm_dir%sdeg" "$seg" "$hs" "$dr")
  bag="$BAG_DIR/${PREFIX}_${name}.bag"

  now=$(date +%s.%N)
  wait_s=$(python3 -c "print(max(0.0, $rec_start - $now))")
  echo "[$name] 段起 $(python3 -c "print($T0 + $idx*$CYC)") → 录制窗 [${rec_start}..${seg_end})  等待 ${wait_s}s"
  python3 -c "import time; time.sleep($wait_s)"

  if ! pgrep -f 'wave_irregular_publisher' > /dev/null; then
    echo "[$name] 实验已结束，停止录制流程"
    break
  fi

  dur_rec=$(python3 -c "print(max(1.0, $seg_end - $rec_start))")
  echo "[$name] 开始录 bag（${dur_rec}s）→ $(basename "$bag")"
  timeout "$dur_rec" rosbag record -O "$bag" "${TOPICS[@]}" \
    > "/tmp/${PREFIX}_${name}_rec.log" 2>&1
  echo "[$name] 完成 大小=$(du -h "$bag" 2>/dev/null | cut -f1)"
done

echo "=== 录制结束，bag 在 $BAG_DIR/${PREFIX}_seg*.bag ==="
ls -1 "$BAG_DIR/${PREFIX}_seg"*.bag 2>/dev/null | wc -l
