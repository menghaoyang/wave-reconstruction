#!/usr/bin/env bash
# 第2.5轮后处理：自动发现 A/B 两组前缀并依次分析。
# 用法： bash postprocess_round25.sh [TS]
#   不给参数时自动取 wave_eval 下最新的 round25a_* / round25b_* 时间戳。
set -uo pipefail
cd "$(dirname "$0")"

EV=/home/ouc/catkin_ws/wave_eval
TS="${1:-}"

if [ -z "$TS" ]; then
  TS=$(ls -1 "$EV"/round25a_*_series.csv 2>/dev/null | sed 's|.*round25a_||; s|_series.csv||' | sort | tail -1)
  if [ -z "$TS" ]; then
    echo "未找到 round25a_*_series.csv"
    exit 1
  fi
  echo "自动选用时间戳：$TS"
fi

run_one() {
  local round="$1" prefix="$2"
  local csv="$EV/${prefix}_series.csv"
  if [ ! -s "$csv" ]; then
    echo "[跳过] $prefix 无数据（$csv）"
    return 0
  fi
  echo
  echo "══════════ 后处理 $round : $prefix ══════════"
  ROUND="$round" PREFIX="$prefix" python3 postprocess_round25.py
}

run_one a "round25a_${TS}"
run_one b "round25b_${TS}"

echo
echo "══════════ 完成 ══════════"
echo "输出： src/docs/report/20261013_round25_dual_peak/{A_2.3配置,B_2.4配置}/"
