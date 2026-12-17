#!/usr/bin/env python3
"""R6.28 按时间段分组对比三个 Tp 口径（区分历史 / 300s 窗后）。"""
import csv
import glob

import numpy as np

G = 9.80665


def tp_bounds(hs):
    if not (np.isfinite(hs) and hs >= 0.1):
        return (2.5, 25.0)
    lo = max((2 * np.pi * hs / (G * (1 / 7.0))) ** 0.5, 2.5)
    hi = min((2 * np.pi * hs / (G * (1 / 3000.0))) ** 0.5, 25.0)
    if lo >= hi:
        hi = min(max(lo * 2.0, 5.0), 25.0)
    return (lo, hi)


def c(rs, n):
    o = []
    for r in rs:
        try:
            o.append(float(r[n]))
        except Exception:
            o.append(float("nan"))
    return np.asarray(o, float)


def stat(g, hs, tm01):
    fin = np.isfinite(g) & (g > 0)
    n = int(fin.sum())
    if n < 50:
        return None
    lo = np.array([tp_bounds(h)[0] for h in hs])
    hi = np.array([tp_bounds(h)[1] for h in hs])
    bad_steep = 100.0 * float(np.mean((g[fin] < lo[fin]) | (g[fin] > hi[fin])))
    bad_tm = np.nan
    m = fin & np.isfinite(tm01) & (tm01 > 0)
    if m.sum() > 50:
        bad_tm = 100.0 * float(np.mean((g[m] / tm01[m]) < 1.0))
    u, cnt = np.unique(np.round(g[fin], 3), return_counts=True)
    return dict(n=n, cov=100.0 * fin.mean(), med=float(np.median(g[fin])),
                iqr=float(np.percentile(g[fin], 75) - np.percentile(g[fin], 25)),
                steep=bad_steep, tm=bad_tm,
                nuniq=int(u.size), top=100.0 * float(cnt.max()) / n)


def main():
    groups = {
        "A. 历史全部 (<=2026-11-24)": [],
        "B. 300s窗后 (2026-11-25 起)": [],
    }
    for p in sorted(glob.glob("/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv")):
        s = p.split("/")[-2]
        try:
            rs = list(csv.DictReader(open(p, errors="replace")))
        except Exception:
            continue
        if len(rs) < 50:
            continue
        key = ("B. 300s窗后 (2026-11-25 起)" if s >= "2026-11-25"
               else "A. 历史全部 (<=2026-11-24)")
        groups[key].append(rs)

    for gname, sess_rows in groups.items():
        if not sess_rows:
            continue
        rows = [r for rs in sess_rows for r in rs]
        hs = c(rows, "hs_ts_4sigma_m")
        tm = c(rows, "lse_tm01_s")
        print()
        print("=" * 92)
        print("%s   会话 %d 个 / 样本 %d 行" % (gname, len(sess_rows), len(rows)))
        print("=" * 92)
        print("%-34s %8s %7s %9s %8s %9s %9s %7s"
              % ("口径", "n", "覆盖", "中位Tp", "IQR", "波陡越界", "Tp<Tm", "唯一值"))
        _zc_col = "zc_tp_spec_s" if (rows and "zc_tp_spec_s" in rows[0]) else "pg_tp_spec_s"
        order = [("UDP tp_spec (=集合谱 pg)", _zc_col),
                 ("集合谱 Tp (pg_tp_spec_s)", "pg_tp_spec_s"),
                 ("LSE 谱 Tp (lse_tp_s)", "lse_tp_s")]
        for label, cn in order:
            a = c(rows, cn)
            st = stat(a, hs, tm)
            if st is None:
                print("%-34s 样本不足" % label)
                continue
            tm_s = ("%8.1f%%" % st["tm"]) if np.isfinite(st["tm"]) else "        -"
            print("%-34s %8d %6.1f%% %9.3f %8.3f %8.1f%% %s %7d"
                  % (label, st["n"], st["cov"], st["med"], st["iqr"],
                     st["steep"], tm_s, st["nuniq"]))

    print()
    print("注：唯一值 = 不同 Tp 取值的个数；该数过小说明该口径在『卡住』。")


if __name__ == "__main__":
    main()
