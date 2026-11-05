#!/usr/bin/env python3
"""比较两个 R5.7 风格 series.csv 在稳态段的 H1/3 结果，用于 1× vs N× 等价性判定。

用法: python3 compare_series_h13.py <a.csv> <b.csv> [steady_sec=300]
"""
import csv
import math
import statistics
import sys

A, B = sys.argv[1], sys.argv[2]
STEADY = float(sys.argv[3]) if len(sys.argv) > 3 else 300.0


def load(path):
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    out = []
    for r in rows:
        try:
            t = float(r['t_sec'])
        except (KeyError, ValueError, TypeError):
            continue
        rec = {'t': t}
        for k in ('gen_h13_m', 'gen_hs_m', 'zc_h13_m', 'zc_hm0_m', 'recon_hs_m'):
            try:
                rec[k] = float(r.get(k, 'nan'))
            except (ValueError, TypeError):
                rec[k] = float('nan')
        out.append(rec)
    out.sort(key=lambda x: x['t'])
    return out


def stats(recs, key):
    v = [r[key] for r in recs if not math.isnan(r[key])]
    if not v:
        return float('nan'), float('nan'), 0
    return statistics.mean(v), statistics.pstdev(v) if len(v) > 1 else 0.0, len(v)


a, b = load(A), load(B)


def steady(recs):
    if not recs:
        return []
    tmax = max(r['t'] for r in recs)
    return [r for r in recs if r['t'] >= tmax - STEADY]


sa, sb = steady(a), steady(b)
print('A=%s rows=%d steady=%d' % (A, len(a), len(sa)))
print('B=%s rows=%d steady=%d' % (B, len(b), len(sb)))
print()

for key in ('gen_h13_m', 'zc_h13_m', 'zc_hm0_m'):
    ma, sda, na = stats(sa, key)
    mb, sdb, nb = stats(sb, key)
    rel = (mb - ma) / ma * 100.0 if ma and not math.isnan(ma) and ma != 0 else float('nan')
    print('%-10s A mean=%.4f sd=%.4f n=%-3d | B mean=%.4f sd=%.4f n=%-3d | diff=%+.3f%%'
          % (key, ma, sda, na, mb, sdb, nb, rel))

print()
# 以各自真值为参照的估计误差
for tag, s in (('A', sa), ('B', sb)):
    pairs = [(r['zc_h13_m'], r['gen_h13_m']) for r in s
             if not math.isnan(r['zc_h13_m']) and not math.isnan(r['gen_h13_m'])]
    if pairs:
        err = statistics.mean((e - g) / g * 100.0 for e, g in pairs)
        print('%s: zc_h13 vs gen_h13 relative error = %+.3f%%  (n=%d pairs)' % (tag, err, len(pairs)))
    else:
        print('%s: no valid pairs' % tag)

print()
print('NOTE: 两次运行的相位原点不同（生成端启动时刻的仿真时间不同），因此不做逐行比对；')
print('      H1/3 是 300 s 窗口统计量，对相位不敏感，可直接比较均值。')
