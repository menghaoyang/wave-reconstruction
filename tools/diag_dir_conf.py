#!/usr/bin/env python3
"""看三路方向口径的置信度分布，用于挑门限。"""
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


def stats(vals, name):
    v = sorted(x for x in vals if x == x)
    if not v:
        print("%-28s 无数据" % name)
        return
    n = len(v)
    q = lambda p: v[min(n - 1, int(p * n))]
    print("%-28s n=%6d  p10=%7.3f  中位=%7.3f  p90=%7.3f  p99=%7.3f  最大=%8.3f"
          % (name, n, q(0.1), q(0.5), q(0.9), q(0.99), v[-1]))


def main():
    pats = sys.argv[1:] or [os.path.expanduser("~/wave_data/csv/*/wave_estimators_part*.csv")]
    files = []
    for p in pats:
        files.extend(sorted(glob.glob(p)))
    rows = []
    for f in files:
        rows.extend(load(f))
    print("文件 %d 行 %d" % (len(files), len(rows)))

    stats([r.get("lse_sigma_deg") for r in rows], "lse_sigma_deg (角展宽)")
    stats([r.get("grad_dir_conf") for r in rows], "grad_dir_conf")
    stats([math.hypot(r.get("probe_dir_corr_x", float("nan")),
                      r.get("probe_dir_corr_y", float("nan")))
           for r in rows if r.get("probe_dir_corr_x") == r.get("probe_dir_corr_x")],
          "|probe corr| (x,y 向量模)")

    # lse_sigma 小的那些行，方向是否稳定？分箱看 1 Hz 抖动
    print("\n=== lse_sigma_deg 分箱 → 相邻行方向抖动（lse_dir）===")
    bins = [(0, 5), (5, 10), (10, 20), (20, 40), (40, 90), (90, 999)]
    for lo, hi in bins:
        jits = []
        prev = None
        for r in rows:
            s = r.get("lse_sigma_deg", float("nan"))
            d = r.get("lse_dir_deg", float("nan"))
            if not (lo <= s < hi) or d != d:
                continue
            if prev is not None:
                jits.append(abs(((d - prev + 180.0) % 360.0) - 180.0))
            prev = d
        if len(jits) > 50:
            jits.sort()
            n = len(jits)
            print("sigma %3d-%3d°: n=%6d 中位|Δ|=%.2f° p90=%.1f°"
                  % (lo, hi, n, jits[n // 2], jits[int(0.9 * n)]))

    print("\n=== grad_dir_conf 分箱 → 相邻行方向抖动（grad_dir）===")
    cbins = [(0.0, 0.1), (0.1, 0.3), (0.3, 0.5), (0.5, 0.7), (0.7, 0.9), (0.9, 9.9)]
    for lo, hi in cbins:
        jits = []
        prev = None
        for r in rows:
            s = r.get("grad_dir_conf", float("nan"))
            d = r.get("grad_dir_deg", float("nan"))
            if not (lo <= s < hi) or d != d:
                continue
            if prev is not None:
                jits.append(abs(((d - prev + 180.0) % 180.0) - 90.0))
            prev = d
        if len(jits) > 50:
            jits.sort()
            n = len(jits)
            print("conf %.1f-%.1f: n=%6d 中位|Δ|=%.2f° p90=%.1f°"
                  % (lo, hi, n, jits[n // 2], jits[int(0.9 * n)]))


if __name__ == "__main__":
    main()
