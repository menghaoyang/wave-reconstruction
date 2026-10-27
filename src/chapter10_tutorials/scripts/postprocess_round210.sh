#!/usr/bin/env bash
# 第 2.10 轮后处理封装：python postprocess_round210.py [PREFIX via env]
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
OUT_DIR="${OUT:-/home/ouc/catkin_ws/src/docs/report/20261019_round210_holes_ext}"
PREFIX="${1:-}"
if [ -n "$PREFIX" ]; then
  PREFIX_ENV="$PREFIX"
else
  PREFIX_ENV=$(ls -d /home/ouc/catkin_ws/wave_eval/r210_*_manifest.csv 2>/dev/null | sort | tail -1 | xargs -r basename | sed 's/_manifest.csv//')
fi
echo "后处理前缀: $PREFIX_ENV → $OUT_DIR"
PREFIX="$PREFIX_ENV" OUT="$OUT_DIR" python3 "$HERE/postprocess_round210.py"
