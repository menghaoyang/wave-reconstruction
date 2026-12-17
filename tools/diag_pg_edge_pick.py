#!/usr/bin/env python3
"""验证「低波高 + 长周期」是否为**谱边缘假峰**（而非真实涌浪）。

判据：若真实涌浪，Tp 应连续分布；若是谱最低频格点被选中，
Tp 会精确落在 1/(k·df) 上且 k 恒为最小值（15/16…）。
"""
import collections
import csv
import glob
import math
import os
import sys

DF = 1.0 / 295.0     # _probe_spectrum seg_sec=295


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

    for lo, hi in [(0.05, 0.2), (0.2, 0.5), (0.5, 1.0), (1.0, 3.0), (3.0, 99.0)]:
        sub = [r for r in rows
               if lo <= r.get("hs_ts_4sigma_m", float("nan")) < hi
               and r.get("pg_tp_spec_s", float("nan")) == r.get("pg_tp_spec_s", float("nan"))]
        if len(sub) < 100:
            continue
        # 每个 Tp 折算到最近的低频格点序号 k = round(1/(Tp*df))
        ks = collections.Counter()
        for r in sub:
            tp = r["pg_tp_spec_s"]
            if tp <= 0:
                continue
            k = int(round(1.0 / (tp * DF)))
            ks[k] += 1
        n = sum(ks.values())
        top = ks.most_common(6)
        print("\nHs %.2f-%.2f  n=%d  帧长=%.0fs (df=1/295)" % (lo, hi, n, 1.0 / DF))
        print("  最低 5 个 k 的占比: %s"
              % ", ".join("k=%d(%.1f%%)" % (k, 100.0 * ks.get(k, 0) / n) for k in (14, 15, 16, 17, 18)))
        print("  最高频的 6 个 k    : %s"
              % ", ".join("k=%d:T=%.2fs(%.1f%%)" % (k, 1.0 / (k * DF), 100.0 * c / n)
                          for k, c in top))


if __name__ == "__main__":
    main()
