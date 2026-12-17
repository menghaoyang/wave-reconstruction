#!/usr/bin/env python3
"""A/B：不同 steep_min 对 Tp 的抑制效果，检验是否只砍掉谱边缘假峰。

对每个候选 steep_min，统计
  · 整体抑制率
  · 被抑制样本落在「最低 k 个频格」(k<=20, 即 T>=14.75 s) 的比例
    —— 若绝大多数落在低频格点，说明砍的是假峰而不是真实涌浪
  · Hs>=1m 时的抑制率（不应过高）
"""
import collections
import csv
import glob
import math
import os
import sys

G = 9.80665
DF = 1.0 / 295.0
CAND = [1 / 3000.0, 1 / 1000.0, 1 / 600.0, 1 / 400.0, 1 / 300.0, 1 / 200.0]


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


def main():
    pats = sys.argv[1:] or [os.path.expanduser("~/wave_data/csv/*/wave_estimators_part*.csv")]
    files = []
    for p in pats:
        files.extend(sorted(glob.glob(p)))
    rows = []
    for f in files:
        rows.extend(load(f))
    print("行数", len(rows))

    samples = []
    for r in rows:
        h = r.get("hs_ts_4sigma_m", float("nan"))
        if not (h == h and h >= 0.1):
            continue
        for key in ("pg_tp_spec_s", "lse_tp_s"):
            tp = r.get(key, float("nan"))
            if not (tp == tp and tp > 0):
                continue
            samples.append((h, tp, key))
    print("有效 (Hs,Tp) 样本", len(samples))

    for smin in CAND:
        tmax_k = math.sqrt(2 * math.pi / (G * smin))
        rej = 0
        rej_low = 0
        rej_hi_hs = 0
        n_hi_hs = 0
        for h, tp, key in samples:
            keep = tp <= math.sqrt(2 * math.pi * h / (G * smin))
            if h >= 1.0:
                n_hi_hs += 1
            if not keep:
                rej += 1
                k = int(round(1.0 / (tp * DF))) if key == "pg_tp_spec_s" else 0
                if k and k <= 20:
                    rej_low += 1
                if h >= 1.0:
                    rej_hi_hs += 1
        print("steep_min=1/%-5.0f  Tmax=%5.1f√Hs  抑制 %5.1f%%  "
              "其中落在最低频格点(k<=20) %5.1f%%   Hs>=1m 抑制 %4.1f%%"
              % (1 / smin, tmax_k, 100.0 * rej / len(samples),
                 100.0 * rej_low / max(rej, 1), 100.0 * rej_hi_hs / max(n_hi_hs, 1)))

    print("\n各候选下 Tmax(Hs)：")
    for hs in (0.1, 0.2, 0.3, 0.5, 1.0, 2.0, 4.0):
        row = ["Hs=%.1f" % hs]
        for smin in CAND:
            row.append("%.1f" % min(25.0, math.sqrt(2 * math.pi * hs / (G * smin))))
        print("  " + "  ".join(row))
    print("  (列顺序 steep_min = " + ", ".join("1/%.0f" % (1 / s) for s in CAND) + ")")


if __name__ == "__main__":
    main()
