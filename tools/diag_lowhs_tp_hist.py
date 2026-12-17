#!/usr/bin/env python3
"""低波高下 LSE / 探针谱 Tp 的实际取值分布，判断收紧 steep_min 是否过度。"""
import collections
import csv
import glob
import math
import os
import sys

G = 9.80665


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


def show(rows, key, hs_lo, hs_hi, tmax_rule):
    sub = [r for r in rows
           if hs_lo <= r.get("hs_ts_4sigma_m", float("nan")) < hs_hi
           and r.get(key, float("nan")) == r.get(key, float("nan"))]
    if len(sub) < 50:
        return
    c = collections.Counter(round(r[key], 2) for r in sub)
    n = len(sub)
    hs_med = sorted(r["hs_ts_4sigma_m"] for r in sub)[n // 2]
    tmax = tmax_rule(hs_med)
    print("\n%s   Hs %.2f-%.2f  n=%d  中位Hs=%.3f  Tmax(1/300)=%.2f s"
          % (key, hs_lo, hs_hi, n, hs_med, tmax))
    tot_keep = 0
    for v, cnt in sorted(c.items()):
        pct = 100.0 * cnt / n
        if pct < 1.0:
            continue
        flag = "keep" if v <= tmax else "KILL"
        if v <= tmax:
            tot_keep += cnt
        print("    Tp=%7.2f  %5.1f%%  %s" % (v, pct, flag))
    print("    → 保留 %.1f%%" % (100.0 * tot_keep / n))


def main():
    pats = sys.argv[1:] or [os.path.expanduser("~/wave_data/csv/*/wave_estimators_part*.csv")]
    files = []
    for p in pats:
        files.extend(sorted(glob.glob(p)))
    rows = []
    for f in files:
        rows.extend(load(f))
    print("行数", len(rows))
    rule = lambda h: math.sqrt(2 * math.pi * h / (G * (1 / 300.0)))
    for key in ("lse_tp_s", "pg_tp_spec_s"):
        for lo, hi in [(0.10, 0.20), (0.20, 0.35)]:
            show(rows, key, lo, hi, rule)


if __name__ == "__main__":
    main()
