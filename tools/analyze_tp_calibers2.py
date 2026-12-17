#!/usr/bin/env python3
"""R6.27 补充：分层分析三个 Tp 口径，找出"何时不一致"。"""
# [历史脚本 R6.31] zc_tp_spec_s 列已于 R6.31 删除，本脚本仅适用于旧 CSV。
import csv
import glob
import math

import numpy as np

G = 9.80665


def tp_bounds(hs):
    if not (np.isfinite(hs) and hs >= 0.1):
        return (2.5, 25.0)
    lo = max(math.sqrt(2 * math.pi * hs / (G * (1 / 7.0))), 2.5)
    hi = min(math.sqrt(2 * math.pi * hs / (G * (1 / 3000.0))), 25.0)
    return (lo, hi)


def load():
    rows = []
    for p in sorted(glob.glob("/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv")):
        try:
            for r in csv.DictReader(open(p)):
                r["_sess"] = p.split("/")[-2]
                rows.append(r)
        except Exception:
            continue
    return rows


def col(rows, name):
    out = []
    for r in rows:
        try:
            out.append(float(r[name]))
        except Exception:
            out.append(float("nan"))
    return np.asarray(out, dtype=float)


rows = load()
hs = col(rows, "hs_ts_4sigma_m")
zc = col(rows, "zc_tp_spec_s")
pg = col(rows, "pg_tp_spec_s")

fz = np.isfinite(zc) & (zc > 0)
fp = np.isfinite(pg) & (pg > 0)
print("样本总数            : %d" % len(rows))
print("zc 有效             : %d (%.1f%%)" % (fz.sum(), 100 * fz.mean()))
print("pg 有效             : %d (%.1f%%)" % (fp.sum(), 100 * fp.mean()))
print("两者都有效          : %d" % (fz & fp).sum())
print("仅 zc 有效          : %d" % (fz & ~fp).sum())
print("仅 pg 有效          : %d" % (fp & ~fz).sum())

both = fz & fp
if both.sum() > 10:
    d = np.abs(zc[both] - pg[both])
    print("\n两者都有效时 |zc-pg|: 中位=%.6f  最大=%.6f  完全相同比例=%.1f%%"
          % (np.median(d), d.max(), 100 * np.mean(d < 1e-9)))
    print("  ⇒ zc_tp_spec_s 与 pg_tp_spec_s 在重叠时段**是同一个数**（同源）")

only_zc = fz & ~fp
if only_zc.sum() > 100:
    g = zc[only_zc]
    h = hs[only_zc]
    print("\n仅 zc 有效的样本（pg 无值）:")
    print("  n=%d  Hs 中位=%.3f m  Tp 中位=%.2f s  Tp p10=%.2f p90=%.2f"
          % (g.size, np.nanmedian(h), np.median(g),
             np.percentile(g, 10), np.percentile(g, 90)))
    lo = np.array([tp_bounds(x)[0] for x in h])
    hi = np.array([tp_bounds(x)[1] for x in h])
    bad = np.mean((g < lo) | (g > hi))
    print("  越界率（新波陡判据）= %.1f%%" % (100 * bad))
    print("  ⇒ 这些是集合谱未收敛/探针不足时的 ZC 逐探针融合值")
    print("     物理上它偏**短**（ZC 对短峰/破碎波更敏感）")

# 按 Hs 分层看两口径
print("\n=== 按 Hs 分层（仅看两者都有效的样本）===")
print("%-12s %8s %10s %10s %10s" % ("Hs 区间", "n", "zc 中位", "pg 中位", "相对差"))
bins = [(0.0, 0.3), (0.3, 0.6), (0.6, 1.2), (1.2, 2.5), (2.5, 10.0)]
for lo_, hi_ in bins:
    m = both & (hs >= lo_) & (hs < hi_)
    if m.sum() < 10:
        continue
    a, b = zc[m], pg[m]
    print("%-12s %8d %10.3f %10.3f %9.2f%%"
          % ("[%.1f,%.1f)" % (lo_, hi_), m.sum(), np.median(a), np.median(b),
             100 * (np.median(a) - np.median(b)) / max(np.median(b), 1e-9)))
