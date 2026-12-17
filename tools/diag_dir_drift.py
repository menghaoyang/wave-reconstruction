#!/usr/bin/env python3
"""诊断 UDP 浪向为什么持续单调变化。

看三路方向口径（lse / probe / grad）随时间的实际取值，以及融合后的行为。
"""
import csv
import glob
import math
import os
import sys


def load(path):
    try:
        with open(path, newline="", errors="replace") as fp:
            r = list(csv.reader(fp))
    except (csv.Error, OSError):
        return []
    if not r:
        return []
    hdr = r[0]
    out = []
    for row in r[1:]:
        if len(row) != len(hdr):
            continue
        d = {}
        for i, k in enumerate(hdr):
            try:
                d[k] = float(row[i])
            except ValueError:
                d[k] = float("nan")
        out.append(d)
    return out


COLS = ["dir_lse_deg", "probe_dir_deg", "grad_dir_deg",
        "lse_dir_deg", "lse_tp_s", "pg_tp_spec_s", "hs_ts_4sigma_m"]


def main():
    pats = sys.argv[1:] or [os.path.expanduser("~/wave_data/csv/*/wave_estimators_part*.csv")]
    files = []
    for p in pats:
        files.extend(sorted(glob.glob(p)))
    rows = []
    for f in files:
        for d in load(f):
            rows.append(d)
    if not rows:
        print("无数据")
        return

    # 取最后 40 行看趋势
    print("总行 =", len(rows))
    print("%8s %9s %9s %9s %9s %8s" % ("t_rel", "dir_lse", "probe", "grad", "lse_dir", "Tp_lse"))
    t0 = rows[0]["t_sec"]
    for d in rows[-40:]:
        def g(k):
            v = d.get(k, float("nan"))
            return "     nan" if v != v else "%8.2f" % v
        print("%8.1f %s %s %s %s %s"
              % (d["t_sec"] - t0, g("dir_lse_deg"), g("probe_dir_deg"),
                 g("grad_dir_deg"), g("lse_dir_deg"), g("lse_tp_s")))

    # 统计各口径的变化率
    print("\n=== 各方向口径相邻行差分 ===")
    for k in ["dir_lse_deg", "probe_dir_deg", "grad_dir_deg"]:
        diffs = []
        prev = None
        for d in rows:
            v = d.get(k, float("nan"))
            if v != v:
                continue
            if prev is not None:
                dd = ((v - prev + 180.0) % 360.0) - 180.0
                diffs.append(abs(dd))
            prev = v
        if diffs:
            diffs.sort()
            n = len(diffs)
            print("%-16s n=%6d  中位|Δ|=%.2f°  p90=%.2f°  最大=%.1f°  >30°占比=%.1f%%"
                  % (k, n, diffs[n // 2], diffs[int(0.9 * n)], diffs[-1],
                     100.0 * sum(1 for x in diffs if x > 30) / n))


if __name__ == "__main__":
    main()
