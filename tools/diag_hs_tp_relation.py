#!/usr/bin/env python3
"""分析 Hs-Tp 联合分布：低波高 + 长周期是否为真实涌浪。

用**鲁棒**的波高口径（4σ / SIG）配对 LSE、探针谱的 Tp，看是否存在
「Hs 小但 Tp 十几秒」的聚集，以及这些点在各口径间是否自洽。
"""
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
    idx = {k: i for i, k in enumerate(hdr)}
    out = []
    for row in r[1:]:
        if len(row) != len(hdr):
            continue
        def f(k):
            i = idx.get(k)
            if i is None or i >= len(row):
                return float("nan")
            try:
                return float(row[i])
            except ValueError:
                return float("nan")
        out.append({k: f(k) for k in idx})
    return out


def finite(v):
    return v == v and abs(v) != float("inf")


def main():
    pats = sys.argv[1:] or [os.path.expanduser("~/wave_data/csv/*/wave_estimators_part*.csv")]
    files = []
    for p in pats:
        files.extend(sorted(glob.glob(p)))
    print("文件数 =", len(files))

    pairs = []   # (hs_robust, tp_lse, tp_pg, tp_used_by_udp)
    n_rows = 0
    for path in files:
        for row in load(path):
            n_rows += 1
            h4 = row.get("hs_ts_4sigma_m", float("nan"))
            hs = row.get("hs_tdsig_m", float("nan"))
            h = h4 if finite(h4) and h4 > 0.05 else hs
            if not (finite(h) and h > 0.05):
                continue
            tl = row.get("lse_tp_s", float("nan"))
            tp = row.get("pg_tp_spec_s", float("nan"))
            if finite(tl) or finite(tp):
                pairs.append((h, tl, tp))

    print("总行 = %d, 有 Hs + 至少一个 Tp 的行 = %d" % (n_rows, len(pairs)))

    # 分 Hs 箱看 Tp 分布
    bins = [(0.05, 0.1), (0.1, 0.2), (0.2, 0.3), (0.3, 0.5), (0.5, 0.8),
            (0.8, 1.2), (1.2, 2.0), (2.0, 3.0), (3.0, 5.0), (5.0, 99.0)]
    def summarize(name, pick):
        print("\n=== %s ===" % name)
        print("Hs 区间        n     Tp_p10  Tp_p50  Tp_p90   >8s%%   >10s%%  >12s%%")
        for lo, hi in bins:
            v = [pick(tl, tp) for h, tl, tp in pairs if lo <= h < hi]
            v = [x for x in v if finite(x) and x > 0]
            if len(v) < 10:
                continue
            v.sort()
            def q(p):
                return v[min(len(v) - 1, int(p * len(v)))]
            n = len(v)
            g8 = 100.0 * sum(1 for x in v if x > 8) / n
            g10 = 100.0 * sum(1 for x in v if x > 10) / n
            g12 = 100.0 * sum(1 for x in v if x > 12) / n
            print("%.2f-%.2f  %6d  %6.2f  %6.2f  %6.2f   %5.1f  %5.1f  %5.1f"
                  % (lo, hi, n, q(0.10), q(0.50), q(0.90), g8, g10, g12))

    summarize("LSE Tp (lse_tp_s)", lambda tl, tp: tl)
    summarize("探针谱 Tp (pg_tp_spec_s, UDP 实际用这个)", lambda tl, tp: tp)

    # 关键：低波高长周期的点，两个口径是否一致？
    print("\n=== Hs<0.5 且 Tp>10s 的点：两个口径是否互相印证 ===")
    sus = [(h, tl, tp) for h, tl, tp in pairs
           if h < 0.5 and ((finite(tl) and tl > 10) or (finite(tp) and tp > 10))]
    both = [x for x in sus if finite(x[1]) and finite(x[2])]
    print("疑似点数 = %d, 其中两口径同时有值 = %d" % (len(sus), len(both)))
    if both:
        agree = [x for x in both if abs(x[1] - x[2]) / max(x[1], x[2]) < 0.15]
        print("两口径相对差 <15%% 的点 = %d (%.1f%%)"
              % (len(agree), 100.0 * len(agree) / len(both)))
        for x in both[:12]:
            h, tl, tp = x
            S_l = 2 * math.pi * h / (G * tl * tl)
            S_p = 2 * math.pi * h / (G * tp * tp)
            print("  Hs=%.3f  lse_Tp=%.2f(S=1/%.0f)  pg_Tp=%.2f(S=1/%.0f)"
                  % (h, tl, 1 / S_l if S_l > 0 else 0, tp, 1 / S_p if S_p > 0 else 0))


if __name__ == "__main__":
    main()
