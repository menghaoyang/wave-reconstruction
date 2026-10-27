#!/usr/bin/env bash
# 第2.6轮后处理入口。
#   用法: bash scripts/postprocess_round26.sh [prefix]
#   默认 prefix 取 wave_eval 下最新的 r26_*manifest 前缀。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EV=/home/ouc/catkin_ws/wave_eval

if [[ $# -ge 1 ]]; then
  PREFIX="$1"
else
  PREFIX="$(ls -1t "${EV}"/r26_*_manifest.csv 2>/dev/null | head -1 | xargs -r basename | sed 's/_manifest.csv$//')"
fi
if [[ -z "${PREFIX:-}" ]]; then
  echo "未找到 r26_* manifest，请显式传入 prefix" >&2
  exit 1
fi

STAMP="$(date +%Y%m%d)"
OUT="${OUT:-/home/ouc/catkin_ws/src/docs/report/${STAMP}_round26_domain_boundary}"

echo "prefix : $PREFIX"
echo "输出   : $OUT"
PREFIX="$PREFIX" OUT="$OUT" python3 "${SCRIPT_DIR}/postprocess_round26.py"
