#!/usr/bin/env bash
# 第 2.7 轮后处理入口。
#   用法: bash scripts/postprocess_round27.sh [prefix]
#   默认 prefix 取 wave_eval 下最新的 r27_*manifest 前缀（排除冒烟 r27s_/r27v_）。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EV=/home/ouc/catkin_ws/wave_eval
STAMP="$(date +%Y%m%d)"
OUT="${OUT:-/home/ouc/catkin_ws/src/docs/report/${STAMP}_round27_domain_extreme}"

if [[ $# -ge 1 ]]; then
  PREFIX="$1"
else
  PREFIX="$(ls -1t "${EV}"/r27_2*_manifest.csv 2>/dev/null | head -1 | xargs -r basename | sed 's/_manifest.csv$//')"
fi
if [[ -z "${PREFIX:-}" ]]; then
  echo "未找到 r27_* manifest，请显式传入 prefix" >&2
  exit 1
fi

echo "prefix : $PREFIX"
echo "输出   : $OUT"
PREFIX="$PREFIX" OUT="$OUT" python3 "${SCRIPT_DIR}/postprocess_round27.py"
