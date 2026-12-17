#!/usr/bin/env python3
"""R6.30 LSE Tp 覆盖率的真相分解。

要回答的问题：
  1. 「贴边门控抑制约 40%」是否成立？抑制到底占多少？
  2. 门控的实际作用范围（edge_bins=2, nf=60 时只拦 bin 0/1 与 58/59）
  3. 23.83% 的 Tp 落在 2.0±0.5 s —— 是真峰还是"贴边但躲过门控"？
  4. 120 s 窗 vs 300 s 窗的巨大差异
"""
import csv
import glob

import numpy as np

FMIN, FMAX, NF, EB = 0.03, 0.50, 60, 2
F = FMIN + (FMAX - FMIN) * np.arange(NF) / (NF - 1)
DF = F[1] - F[0]


def main():
    # 按会话分组：以 2026-11-25（300 s 窗上线）为界
    groups = {"A. <=2026-11-24 (120s 窗)": [], "B. >=2026-11-25 (300s 窗)": []}
    for p in sorted(glob.glob("/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv")):
        s = p.split("/")[-2]
        try:
            rows = list(csv.DictReader(open(p, errors="replace")))
        except Exception:
            continue
        if len(rows) < 20:
            continue
        k = "A. <=2026-11-24 (120s 窗)" if s < "2026-11-25" else "B. >=2026-11-25 (300s 窗)"
        groups[k].append(rows)

    # 门控作用范围
    tp_gate_lo = 1.0 / F[EB - 1]                 # bin 1
    tp_gate_hi = 1.0 / F[NF - EB]                # bin 58
    print("门控参数: edge_bins=%d, nf=%d, fmin=%.2f, fmax=%.2f" % (EB, NF, FMIN, FMAX))
    print("  低频门控覆盖: bin 0..%d  → Tp > %.2f s 会被抑制" % (EB - 1, tp_gate_lo))
    print("  高频门控覆盖: bin %d..%d → Tp < %.2f s 会被抑制" % (NF - EB, NF - 1, tp_gate_hi))
    print("  ⚠ 注意：%.2f ~ %.2f s 之间**不受门控保护**" % (tp_gate_hi, tp_gate_lo))
    print()

    for gname, sess in groups.items():
        if not sess:
            continue
        rows = [r for rs in sess for r in rs]

        def c(n):
            o = []
            for r in rows:
                try:
                    o.append(float(r[n]))
                except Exception:
                    o.append(float("nan"))
            return np.asarray(o, float)

        ns = c("lse_n_samples")
        tp = c("lse_tp_s")
        rss = c("lse_rss_norm")
        hs = c("hs_ts_4sigma_m")

        est_ok = np.isfinite(ns) & (ns > 0)
        tp_v = est_ok & np.isfinite(tp) & (tp > 0)
        tp_nan = est_ok & ~(np.isfinite(tp) & (tp > 0))

        print("=" * 84)
        print("%s   会话 %d / 行 %d" % (gname, len(sess), len(rows)))
        print("=" * 84)
        print("  LSE 估计成功 : %6d (%.1f%%)" % (est_ok.sum(), 100.0 * est_ok.mean()))
        print("  Tp 有值      : %6d (%.1f%% of 成功, %.1f%% of 全部)"
              % (tp_v.sum(), 100.0 * tp_v.sum() / max(est_ok.sum(), 1),
                 100.0 * tp_v.sum() / len(rows)))
        print("  Tp = NaN     : %6d (%.1f%% of 成功)  ← 被抑制"
              % (tp_nan.sum(), 100.0 * tp_nan.sum() / max(est_ok.sum(), 1)))

        if tp_v.sum() > 50:
            a = tp[tp_v]
            print()
            print("  Tp 有值部分: 中位=%.3f  p10=%.3f  p90=%.3f  min=%.3f  max=%.3f"
                  % (np.median(a), np.percentile(a, 10), np.percentile(a, 90),
                     a.min(), a.max()))
            # 分区统计：门控本该拦 vs 不受保护区
            in_hi_guard = a < tp_gate_hi            # 应已被抑制（若出现=漏网）
            in_gap = (a >= tp_gate_hi) & (a <= tp_gate_lo)
            in_lo_guard = a > tp_gate_lo
            print("    < %.2f s（门控应拦，出现即漏网）: %6d (%.1f%%)"
                  % (tp_gate_hi, in_hi_guard.sum(),
                     100.0 * in_hi_guard.mean()))
            print("    %.2f~%.2f s（★不受门控保护的区间）: %6d (%.1f%%)"
                  % (tp_gate_hi, tp_gate_lo, in_gap.sum(),
                     100.0 * in_gap.mean()))
            print("    > %.2f s（门控应拦）              : %6d (%.1f%%)"
                  % (tp_gate_lo, in_lo_guard.sum(),
                     100.0 * in_lo_guard.mean()))
            # 2.0~2.5 s 细分
            near2 = (a >= 1.9) & (a <= 2.6)
            if near2.any():
                print("    其中 1.9~2.6 s 区间: %d (%.1f%%)  中位=%.3f"
                      % (near2.sum(), 100.0 * near2.mean(),
                         np.median(a[near2])))
                # 这些行的物理自洽性
                m = tp_v & np.isfinite(hs) & (hs > 0)
                sub = m & (tp >= 1.9) & (tp <= 2.6)
                if sub.sum() > 20:
                    r2 = tp[sub] / np.maximum(hs[sub], 1e-9)
                    print("    ↑ 这些行的 Tp/Hs 中位 = %.2f（风浪典型 4~6）" % np.median(r2))
                    rr = rss[sub]
                    rr = rr[np.isfinite(rr)]
                    if rr.size:
                        print("    ↑ 这些行的 rss_norm 中位 = %.4f" % np.median(rr))
        print()


if __name__ == "__main__":
    main()
