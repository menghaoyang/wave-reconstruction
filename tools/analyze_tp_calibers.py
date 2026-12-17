#!/usr/bin/env python3
"""R6.27 三个 Tp 口径的精度对比。
# [历史脚本 R6.31] zc_tp_spec_s 列已于 R6.31 删除，本脚本仅适用于旧 CSV。

CSV 里的三个 Tp：
  · zc_tp_spec_s   —— 上跨零点口径的谱峰周期（ZC 探针融合 rFFT）
  · pg_tp_spec_s   —— 探针谱集合谱峰 Tp
  · （UDP 用的 snap.tp_spec 就是 fused_tp_spec，与上面两者同源但融合路径不同）

问题：没有外部真值，无法算"绝对误差"。可行的判据有三类：
  A. 物理自洽：与 Hs 的联合分布是否落在波陡允许域内（越界率 = 明显错值）
  B. 变异系数：同一海况下短期抖动（越小越稳）
  C. 互一致性：两两中位偏差 / 相关（谁和谁一致）

对 A 用**新波陡判据**（steep ∈ [1/3000, 1/7]）逐样本判定。
"""
import csv
import glob
import math
import sys

import numpy as np

G = 9.80665
STEEP_MAX = 1.0 / 7.0
STEEP_MIN = 1.0 / 3000.0


def tp_bounds(hs):
    if not (np.isfinite(hs) and hs >= 0.1):
        return (2.5, 25.0)
    lo = max(math.sqrt(2 * math.pi * hs / (G * STEEP_MAX)), 2.5)
    hi = min(math.sqrt(2 * math.pi * hs / (G * STEEP_MIN)), 25.0)
    return (lo, hi)


def old_bounds(hs):
    """R6.27 之前的判据，用于对照。"""
    if not (np.isfinite(hs) and hs >= 0.1):
        return (2.5, 20.0)
    return (max(2.4 * math.sqrt(hs), 2.5), min(9.5 * math.sqrt(hs), 20.0))


def load(pattern="/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv"):
    rows = []
    for p in sorted(glob.glob(pattern)):
        try:
            for r in csv.DictReader(open(p)):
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


def stat(name, a, hs):
    g = a[np.isfinite(a)]
    if g.size < 10:
        print("  %-16s 有效样本不足 (%d)" % (name, g.size))
        return None
    lo = np.array([tp_bounds(h)[0] for h in hs])
    hi = np.array([tp_bounds(h)[1] for h in hs])
    olo = np.array([old_bounds(h)[0] for h in hs])
    ohi = np.array([old_bounds(h)[1] for h in hs])
    m = np.isfinite(a)
    new_bad = np.mean((a[m] < lo[m]) | (a[m] > hi[m]))
    old_bad = np.mean((a[m] < olo[m]) | (a[m] > ohi[m]))
    print("  %-16s n=%6d  中位=%7.3f s  IQR=%6.3f  CV=%5.1f%%  越界(新)=%5.1f%%  越界(旧)=%5.1f%%"
          % (name, g.size, np.median(g),
             np.percentile(g, 75) - np.percentile(g, 25),
             100 * np.std(g) / max(np.median(g), 1e-9),
             100 * new_bad, 100 * old_bad))
    return g


def main():
    rows = load()
    if not rows:
        print("无 CSV 数据")
        return
    print("样本总数: %d" % len(rows))
    hs = col(rows, "hs_ts_4sigma_m")
    zc = col(rows, "zc_tp_spec_s")
    pg = col(rows, "pg_tp_spec_s")
    print()
    print("=== 三个 Tp 口径的分布与物理自洽性 ===")
    stat("zc_tp_spec_s", zc, hs)
    stat("pg_tp_spec_s", pg, hs)
    print()
    print("=== 两两对比（同时有效的样本）===")
    m = np.isfinite(zc) & np.isfinite(pg) & (zc > 0) & (pg > 0)
    if m.sum() > 10:
        a, b = zc[m], pg[m]
        d = a - b
        print("  n=%d" % m.sum())
        print("  zc 中位=%.3f  pg 中位=%.3f  差中位=%+.3f s (%+.1f%%)"
              % (np.median(a), np.median(b), np.median(d),
                 100 * np.median(d) / max(np.median(b), 1e-9)))
        print("  |差| 中位=%.3f s   p90=%.3f s   相对差中位=%.1f%%"
              % (np.median(np.abs(d)), np.percentile(np.abs(d), 90),
                 100 * np.median(np.abs(d) / np.maximum(np.abs(b), 1e-9))))
        if a.size > 20:
            try:
                r = float(np.corrcoef(a, b)[0, 1])
                print("  Pearson r = %.3f" % r)
            except Exception:
                pass
    else:
        print("  同时有效的样本不足")


if __name__ == "__main__":
    main()
