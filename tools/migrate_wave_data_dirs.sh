#!/usr/bin/env bash
# R6.25 历史数据迁移：wave_data/<session>/{*.bag,*.csv}
#                       -> wave_data/bag/<session>/*.bag
#                       -> wave_data/csv/<session>/*.csv
# 同分区 rename，瞬时完成；幂等，可重复执行。
set -u
ROOT=/home/ouc/wave_data
BAGD="$ROOT/bag"
CSVD="$ROOT/csv"
mkdir -p "$BAGD" "$CSVD"

moved_bag=0
moved_csv=0
sess=0
for d in "$ROOT"/2*/; do
    [ -d "$d" ] || continue
    name=$(basename "$d")
    sess=$((sess + 1))
    # 跳过已经在新结构里的
    case "$name" in bag|csv) continue ;; esac

    # bag 类（含 .bag.active 残留）
    shopt -s nullglob
    bags=("$d"*.bag "$d"*.bag.active)
    if [ ${#bags[@]} -gt 0 ]; then
        mkdir -p "$BAGD/$name"
        for f in "${bags[@]}"; do
            [ -e "$f" ] || continue
            mv -f "$f" "$BAGD/$name/" && moved_bag=$((moved_bag + 1))
        done
    fi
    # csv 类
    csvs=("$d"*.csv)
    if [ ${#csvs[@]} -gt 0 ]; then
        mkdir -p "$CSVD/$name"
        for f in "${csvs[@]}"; do
            [ -e "$f" ] || continue
            mv -f "$f" "$CSVD/$name/" && moved_csv=$((moved_csv + 1))
        done
    fi
    # 目录空了就删掉
    rmdir "$d" 2>/dev/null || true
done

echo "session 处理数 : $sess"
echo "迁移 bag 文件  : $moved_bag"
echo "迁移 csv 文件  : $moved_csv"
echo
echo "=== 新结构 ==="
echo "  bag 会话数: $(ls -1d "$BAGD"/2*/ 2>/dev/null | wc -l)"
echo "  csv 会话数: $(ls -1d "$CSVD"/2*/ 2>/dev/null | wc -l)"
echo
echo "=== 残留（根目录下不应对应 2* 目录）==="
ls -1d "$ROOT"/2*/ 2>/dev/null || echo "  ✓ 无残留"
echo
echo "=== 总量对比 ==="
du -sh "$BAGD" "$CSVD" 2>/dev/null
