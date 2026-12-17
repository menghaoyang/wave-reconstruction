#!/usr/bin/env python3
"""R6.29 验证：pg 复用 zc 缓存后，预热期 vs 复用期的 zc/pg 一致性。

pg 按 20 s 节流，CSV 1 Hz 采样 ⇒ 即使同源，pg 列在两次更新之间也会 hold，
所以"完全相同比例"应按 pg 的**更新时刻**统计，而不是逐行比较。
这里用差分找 pg 的更新点（值变化处），只在更新点上比较。
"""
import csv
import glob
import sys

import numpy as np


def main():
    files = sorted(glob.glob("/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv"))
    if not files:
        print("无 CSV")
        return
    p = files[-1]
    rows = list(csv.DictReader(open(p, errors="replace")))
    print("session: %s   rows=%d" % (p.split("/")[-2], len(rows)))

    def c(n):
        o = []
        for r in rows:
            try:
                o.append(float(r[n]))
            except Exception:
                o.append(float("nan"))
        return np.asarray(o, float)

    t = c("t_sec")
    # R6.31：zc_tp_spec_s 已删；旧 CSV 才有该列
    if "zc_tp_spec_s" not in (rows[0] if rows else {}):
        print("提示：当前 CSV 已无 zc_tp_spec_s 列（R6.31 删列），本脚本仅适用于旧 CSV")
        return
    zc = c("zc_tp_spec_s")
    pg = c("pg_tp_spec_s")

    fin = np.isfinite(zc) & np.isfinite(pg) & (zc > 0) & (pg > 0)
    if fin.sum() < 10:
        print("样本不足")
        return

    # 找 pg 的更新点：与前一行不同即视为新值（pg 20 s 节流 ⇒ 稀疏变化）
    idx = np.flatnonzero(fin)
    upd = [idx[0]]
    for k in range(1, idx.size):
        i = idx[k]
        j = idx[k - 1]
        if abs(pg[i] - pg[j]) > 1e-9:
            upd.append(i)
    upd = np.asarray(upd, int)
    print("pg 更新点: %d 个（总有效 %d 行）" % (upd.size, fin.sum()))

    # 在更新点比较 zc 与 pg
    d = np.abs(zc[upd] - pg[upd])
    rel = d / np.maximum(np.abs(pg[upd]), 1e-9)
    same = d < 1e-9
    print()
    print("=== 在 pg 更新点上的 zc/pg 一致性 ===")
    print("  完全相同      : %d / %d  (%.1f%%)"
          % (same.sum(), upd.size, 100.0 * same.mean()))
    if (~same).any():
        print("  有差异        : %d 个, |差| 中位=%.3f s 最大=%.3f s"
              % ((~same).sum(), np.median(d[~same]), d[~same].max()))

    # 按时间分段：前 240 s（预热）vs 之后
    t0 = t[upd][0]
    age = t[upd] - t0
    for lo, hi, label in ((0, 240, "预热期 (0~240 s)"), (240, 1e9, "复用期 (>240 s)")):
        m = (age >= lo) & (age < hi)
        if m.sum() < 3:
            continue
        dd = d[m]
        print("  %-18s n=%-4d 相同率=%5.1f%%  |差|中位=%.3f 最大=%.3f"
              % (label, m.sum(), 100.0 * np.mean(dd < 1e-9),
                 np.median(dd), dd.max()))

    # 网格检查（全量）
    fs, n_seg = 2.0, 590
    df = fs / n_seg
    g = zc[np.isfinite(zc) & (zc > 0)]
    ks = np.round((1.0 / g) / df)
    on_grid = np.abs((1.0 / g) - ks * df) < 1e-6
    print()
    print("=== Tp 插值效果（全量 zc 列）===")
    print("  落在 1/(k·df) 网格上: %.1f%%   （插值前为 100%%）"
          % (100.0 * on_grid.mean()))
    print("  唯一值个数: %d   （插值前该时段约 15 个）" % np.unique(np.round(g, 4)).size)


if __name__ == "__main__":
    main()
