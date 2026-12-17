#!/usr/bin/env python3
"""R6.30 诊断：LSE Tp 被贴边门控抑制的比例与原因分解。

CSV 里没有 tp_edge / tp_raw_s 列，所以用间接判据：
  有效 LSE 结果 = lse_n_samples 有值（>0）——即估计成功、未走 fail 分支
  Tp 缺失      = 同一行 lse_tp_s 为 NaN
理论上门控是「Tp 缺失」的主因（其他 fail 分支会让 n_samples 也为 NaN）。
"""
import csv
import glob
import sys

import numpy as np

G = 9.80665


def tp_bounds(hs):
    if not (np.isfinite(hs) and hs >= 0.1):
        return (2.5, 25.0)
    lo = max((2 * np.pi * hs / (G * (1 / 7.0))) ** 0.5, 2.5)
    hi = min((2 * np.pi * hs / (G * (1 / 3000.0))) ** 0.5, 25.0)
    return (lo, hi)


def main():
    pats = sys.argv[1:] or ["/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv"]
    tot = 0
    est_ok = 0          # n_samples 有效 = 估计成功
    tp_ok = 0           # 且 Tp 有值
    tp_nan = 0          # 估计成功但 Tp 缺失
    nans = []
    tps = []
    for p in sorted(glob.glob(pats[0])):
        try:
            rows = list(csv.DictReader(open(p, errors="replace")))
        except Exception:
            continue
        for r in rows:
            tot += 1
            try:
                ns = float(r["lse_n_samples"])
            except Exception:
                ns = float("nan")
            try:
                tp = float(r["lse_tp_s"])
            except Exception:
                tp = float("nan")
            if not (np.isfinite(ns) and ns > 0):
                continue
            est_ok += 1
            if np.isfinite(tp) and tp > 0:
                tp_ok += 1
                tps.append(tp)
            else:
                tp_nan += 1
                try:
                    nans.append(float(r["lse_n_samples"]))
                except Exception:
                    pass

    if est_ok == 0:
        print("无有效 LSE 样本")
        return
    print("CSV 总行数            : %d" % tot)
    print("LSE 估计成功(n_samples>0): %d (%.1f%%)" % (est_ok, 100.0 * est_ok / tot))
    print("  其中 Tp 有值         : %d (%.1f%% of 成功)" % (tp_ok, 100.0 * tp_ok / est_ok))
    print("  其中 Tp = NaN        : %d (%.1f%% of 成功)  ← 贴边门控 + 其他抑制"
          % (tp_nan, 100.0 * tp_nan / est_ok))
    print()
    print("⇒ 「覆盖 60.5%%」的口径是：Tp 有值 / CSV 总行数 = %.1f%%"
          % (100.0 * tp_ok / tot))
    print("   若只算估计成功的行，Tp 覆盖率 = %.1f%%" % (100.0 * tp_ok / est_ok))

    if tps:
        a = np.asarray(tps)
        print()
        print("=== Tp 有值部分的分布 ===")
        print("  中位=%.3f  p10=%.3f  p90=%.3f  min=%.3f  max=%.3f"
              % (np.median(a), np.percentile(a, 10), np.percentile(a, 90),
                 a.min(), a.max()))
        # 贴边值特征：1/fmax=2.0, 1/fmin=33.33；nf=60 时前 2 bin 到 26.5、后 2 bin 到 2.07
        for v, label in ((2.0, "1/fmax=2.0"), (33.333, "1/fmin=33.33")):
            near = np.sum(np.abs(a - v) < 0.5)
            print("  距 %s 在 ±0.5 s 内: %d (%.2f%%)"
                  % (label, near, 100.0 * near / a.size))


if __name__ == "__main__":
    main()
