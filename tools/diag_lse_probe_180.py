#!/usr/bin/env python3
"""检查现场 CSV 里 lse_dir（mod180）与 probe_dir（360°）的一致性基线。

做法：把 probe 折叠到 mod180 域，与 lse_dir 比较圆距。
这是「放开 360° 之前」两口径能否互相印证的基线。
"""
import csv
import glob
import os
import sys

import numpy as np


def load(session):
    out = []
    for p in sorted(glob.glob(os.path.expanduser(
            "~/wave_data/csv/%s/wave_estimators_part*.csv" % session))):
        try:
            r = list(csv.reader(open(p, newline="", errors="replace")))
        except OSError:
            continue
        if not r:
            continue
        h = r[0]
        ix = {k: i for i, k in enumerate(h)}
        for row in r[1:]:
            if len(row) != len(h):
                continue
            d = {}
            for k, i in ix.items():
                try:
                    d[k] = float(row[i])
                except ValueError:
                    d[k] = float("nan")
            out.append(d)
    return out


def main():
    sessions = sys.argv[1:] or ["2026-11-23_153544", "2026-11-25_180901"]
    for s in sessions:
        rows = load(s)
        if not rows:
            print("%s: 无数据" % s)
            continue
        pairs = []
        for d in rows:
            a = d.get("lse_dir_deg", float("nan"))
            b = d.get("probe_dir_deg", float("nan"))
            if a == a and b == b:
                pairs.append((a, b))
        print("\n=== %s  行 %d  配对 %d ===" % (s, len(rows), len(pairs)))
        if not pairs:
            continue
        a = np.array([x[0] for x in pairs]) % 180.0
        b = np.array([x[1] for x in pairs]) % 180.0
        dd = np.abs((a - b + 90.0) % 180.0 - 90.0)
        dd.sort()
        n = dd.size
        q = lambda p: dd[min(n - 1, int(p * n))]
        print("  mod180 圆距：中位 %.2f°  p25 %.2f°  p75 %.2f°  p90 %.2f°"
              % (q(0.5), q(0.25), q(0.75), q(0.9)))
        for thr in (5, 10, 15, 30, 45):
            print("    一致率(<=%2d°): %5.1f%%" % (thr, 100.0 * np.mean(dd <= thr)))
        # probe 的 360 取值分布，看是否存在 180 双峰
        p360 = np.array([x[1] for x in pairs]) % 360.0
        print("  probe 360° 分位: p10=%.0f p50=%.0f p90=%.0f"
              % tuple(np.percentile(p360, [10, 50, 90])))
        # probe 相对 lse 落在哪个分支
        near = np.abs((p360 - a + 180.0) % 360.0 - 180.0)
        near2 = np.abs((p360 + 180.0 - a + 180.0) % 360.0 - 180.0)
        branch0 = np.mean(near <= near2)
        print("  probe 更接近 lse 的「原分支」比例 = %.1f%%（另一半 = 180° 翻转）"
              % (100.0 * branch0))


if __name__ == "__main__":
    main()
