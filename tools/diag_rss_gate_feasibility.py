#!/usr/bin/env python3
"""R6.31 决策验证：rss_norm / m0_spec:m0 能否区分 LSE 病态样本？

背景：300 s 窗下 LSE Tp 有 22.6% 堆在 bin 2 (21.771 s)，其中 59.7% 波陡超出
物理上限 1/3000。要问的是：能否用 rss_norm（或 m0_spec/m0）把它们筛掉？

**先别假设**——R6.20 曾论证「rss≈0 本身不是缺陷」（窄带海面 + 96 参数模型
本来就该拟合得很好），所以这里必须实测比较病态 bin 与正常 bin 的分布是否可分。
"""
import csv
import glob

import numpy as np

G = 9.80665
FMIN, FMAX, NF = 0.03, 0.50, 60
F = FMIN + (FMAX - FMIN) * np.arange(NF) / (NF - 1)
TP = 1.0 / F


def load_300s():
    rows = []
    for p in sorted(glob.glob("/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv")):
        s = p.split("/")[-2]
        if s < "2026-11-25":
            continue
        try:
            rows += list(csv.DictReader(open(p, errors="replace")))
        except Exception:
            pass
    return rows


def c(rows, n):
    o = []
    for r in rows:
        try:
            o.append(float(r[n]))
        except Exception:
            o.append(float("nan"))
    return np.asarray(o, float)


def main():
    rows = load_300s()
    print("300 s 窗样本: %d 行" % len(rows))
    tp = c(rows, "lse_tp_s")
    hs = c(rows, "hs_ts_4sigma_m")
    rss = c(rows, "lse_rss_norm")
    ns = c(rows, "lse_n_samples")

    est = np.isfinite(ns) & (ns > 0)
    tv = est & np.isfinite(tp) & (tp > 0)
    print("LSE 成功 %d / Tp 有值 %d" % (est.sum(), tv.sum()))

    # 波陡判据作为"真值"（哪些 Tp 物理上不成立）
    with np.errstate(invalid="ignore"):
        steep_ok = (hs > 0) & (tp > 0) & \
                   (2 * np.pi * hs / (G * tp ** 2) >= 1.0 / 3000.0)
    bad = tv & ~steep_ok           # 物理上不可能的 Tp
    good = tv & steep_ok           # 物理上成立
    print("  Tp 物理成立 %d (%.1f%%)  不成立 %d (%.1f%%)"
          % (good.sum(), 100.0 * good.mean(), bad.sum(), 100.0 * bad.mean()))

    print()
    print("=" * 92)
    print("① rss_norm 能否区分「物理不成立」的 Tp？")
    print("=" * 92)
    r_good = rss[good & np.isfinite(rss)]
    r_bad = rss[bad & np.isfinite(rss)]
    print("  物理成立  rss_norm: n=%d  p10=%.2e 中位=%.2e  p90=%.2e"
          % (r_good.size, np.percentile(r_good, 10), np.median(r_good),
             np.percentile(r_good, 90)))
    print("  物理不成立 rss_norm: n=%d  p10=%.2e 中位=%.2e  p90=%.2e"
          % (r_bad.size, np.percentile(r_bad, 10), np.median(r_bad),
             np.percentile(r_bad, 90)))
    if r_good.size and r_bad.size:
        print("  ⇒ 中位倍数（不成立/成立）= %.2e / %.2e = %.2f×"
              % (np.median(r_bad), np.median(r_good),
                 np.median(r_bad) / max(np.median(r_good), 1e-30)))
        # 若两者重叠严重，说明 rss_norm 不可分
        overlap = ((r_bad >= np.percentile(r_good, 10)) &
                   (r_bad <= np.percentile(r_good, 90))).mean()
        print("  ⇒ 不成立样本落在成立样本 p10~p90 内的比例 = %.1f%%" % (100 * overlap))
        print("  ⇒ 结论：%s"
              % ("**不可用**（分布基本重叠，无法设阈值）" if overlap > 0.6
                 else "有区分度，可设阈值"))

    print()
    print("=" * 92)
    print("② 按 bin 看 rss_norm（找病态 bin 的特征）")
    print("=" * 92)
    print("%-5s %10s %8s %10s %12s %12s" %
          ("bin", "Tp(s)", "n", "占用比例", "rss中位", "波陡不成立"))
    ks = np.argmin(np.abs(1.0 / tp[:, None] - F[None, :]), axis=1) if tv.any() else None
    for k in range(0, 10):
        m = tv & (ks == k)
        if m.sum() < 20:
            continue
        rr = rss[m & np.isfinite(rss)]
        bb = (bad & (ks == k)).sum()
        print("%-5d %10.3f %8d %9.1f%% %12.2e %11.1f%%"
              % (k, TP[k], m.sum(), 100.0 * m.sum() / tv.sum(),
                 np.median(rr) if rr.size else np.nan,
                 100.0 * bb / max(m.sum(), 1)))

    print()
    print("=" * 92)
    print("③ 若用 rss_norm 上限做门控，会误杀多少正常样本？（扫描阈值）")
    print("=" * 92)
    print("%-14s %14s %14s" % ("rss_norm 阈值", "拦住的不成立", "误杀的正常"))
    for thr in (1e-5, 3e-5, 1e-4, 3e-4, 1e-3, 1e-2, 1e-1):
        hit = (r_bad < thr).mean() * 100 if r_bad.size else 0.0
        kill = (r_good < thr).mean() * 100 if r_good.size else 0.0
        print("< %-12.0e %13.1f%% %13.1f%%" % (thr, hit, kill))
    print()
    print("说明：若「拦住的不成立」低而「误杀的正常」高，则 rss_norm 方向相反，不可用。")


if __name__ == "__main__":
    main()
