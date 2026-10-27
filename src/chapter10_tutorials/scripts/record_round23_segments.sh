#!/usr/bin/env bash
# 第2.3轮「分工况分段录制」：按 660s 段边界，为每个海况工况录一个 rosbag。
#
# 用途：每段一个 bag，可在 Foxglove 中回放逐工况观察，或用
#       scripts/bag_to_video.sh 导出视频（rosbag → 逐帧渲染 → mp4）。
#
# 时间基准：以 series.csv 的首行为 t0（实验实际启动时刻），段长 = DUR + TRANS = 660s。
# 只录稳态窗 [start+SKIP, end)，跳过收敛期，减小体积并避免过渡期数据混入。
#
# 用法：
#   bash record_round23_segments.sh <csv_prefix> [start_seg]
#   例：bash record_round23_segments.sh round23_20261012_212759 3   # 从第3段开始
set -uo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

EVAL_DIR=/home/ouc/catkin_ws/wave_eval
BAG_DIR=/home/ouc/catkin_ws/wave_bags
PREFIX="${1:?用法: $0 <csv_prefix> [start_seg]}"
START_SEG="${2:-1}"

DUR=600
TRANS=60
CYC=$((DUR + TRANS))
N_SEG=10
SKIP=180          # 每段跳过收敛期（秒），从段起点算起
HS_LIST="0.5 0.5 0.5 0.5 0.5 4.0 4.0 4.0 4.0 4.0"
DIR_LIST="5 45 90 135 175 5 45 90 135 175"

TOPICS=(
  /livox/lidar
  /wave/summary_gen
  /wave/params_zc
  /wave/params_sig
  /wave/probe_grid_params
  /wave/probe_grid_spectrum
  /wave/probe_grid_spec_psd
  /wave/probe_dir
  /wave/grad_dir
  /wave/grid_stats
)

SERIES="$EVAL_DIR/${PREFIX}_series.csv"
[ -f "$SERIES" ] || { echo "找不到 $SERIES"; exit 1; }

# t0 = series.csv 第一行 t_sec（绝对秒）
T0=$(python3 -c "
import csv
with open('$SERIES') as f:
    r = csv.DictReader(f)
    print(next(r)['t_sec'])
")
echo "实验起点 t0=$T0  段长=${CYC}s  跳过收敛期=${SKIP}s"

mkdir -p "$BAG_DIR"

hs_of() { echo "$HS_LIST" | cut -d' ' -f$1; }
dir_of() { echo "$DIR_LIST" | cut -d' ' -f$1; }

for seg in $(seq "$START_SEG" "$N_SEG"); do
  idx=$((seg - 1))
  seg_start=$(python3 -c "print($T0 + $idx*$CYC)")
  rec_start=$(python3 -c "print($T0 + $idx*$CYC + $SKIP)")
  seg_end=$(python3 -c "print($T0 + $idx*$CYC + $DUR)")
  hs=$(hs_of "$seg"); dr=$(dir_of "$seg")
  name=$(printf "seg%02d_Hs%sm_dir%sdeg" "$seg" "$hs" "$dr")
  bag="$BAG_DIR/${PREFIX}_${name}.bag"

  now=$(date +%s.%N)
  wait_s=$(python3 -c "print(max(0.0, $rec_start - $now))")
  echo "[$name] 段起 $seg_start -> 录制窗 [${rec_start}..${seg_end}) 还需等待 ${wait_s}s"
  python3 -c "import time; time.sleep($wait_s)"
  if ! pgrep -f 'wave_irregular_publisher' > /dev/null; then
    echo "[$name] 实验已结束，停止录制流程"
    break
  fi

  dur_rec=$(python3 -c "print(max(1.0, $seg_end - $rec_start))")
  echo "[$name] 开始录 bag: $bag （${dur_rec}s）"
  timeout "$dur_rec" rosbag record -O "$bag" "${TOPICS[@]}" > "/tmp/${PREFIX}_${name}_rec.log" 2>&1
  sz=$(du -h "$bag" 2>/dev/null | cut -f1)
  echo "[$name] 录制完成 大小=$sz"
done

echo "=== 分段录制结束，bag 在 $BAG_DIR/${PREFIX}_seg*.bag ==="
