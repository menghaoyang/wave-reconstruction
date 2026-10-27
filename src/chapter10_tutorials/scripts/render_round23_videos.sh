#!/usr/bin/env bash
# 批量把某轮的工况 bag 全部渲染成视频。
#
# 用法：
#   bash render_round23_videos.sh [prefix] [step] [fps]
#   例：bash render_round23_videos.sh round23_20261012_212759 3 10
set -uo pipefail
source /opt/ros/noetic/setup.bash
source /home/ouc/catkin_ws/devel/setup.bash

PREFIX="${1:-round23_20261012_212759}"
STEP="${2:-3}"
FPS="${3:-10}"
BAG_DIR=/home/ouc/catkin_ws/wave_bags
VID_DIR=/home/ouc/catkin_ws/wave_videos
SCRIPT=/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/bag_to_video.py

mkdir -p "$VID_DIR"
shopt -s nullglob
bags=("$BAG_DIR/${PREFIX}_seg"*.bag)
if [ ${#bags[@]} -eq 0 ]; then
  echo "未找到 $BAG_DIR/${PREFIX}_seg*.bag"
  exit 1
fi

echo "待渲染 ${#bags[@]} 个 bag（step=$STEP fps=$FPS）"
for b in "${bags[@]}"; do
  base=$(basename "$b" .bag)
  # 去掉前缀与下划线，只留 segNN_HsXm_dirYdeg
  name=${base#"${PREFIX}_"}
  out="$VID_DIR/${name}.mp4"
  if [ -s "$out" ]; then
    echo "[跳过] $name 已存在"
    continue
  fi
  echo "[渲染] $name"
  python3 "$SCRIPT" "$b" --step "$STEP" --fps "$FPS" --out "$out" 2>&1 | tail -2
done

echo "=== 视频输出目录 $VID_DIR ==="
ls -lh "$VID_DIR"/*.mp4 2>/dev/null | awk '{print $5, $9}'
