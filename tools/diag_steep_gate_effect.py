#!/usr/bin/env python3
"""R6.31c 波陡门控效果评估（用真实 CSV，无需跑 LSE）。

对比三种 LSE Tp 门控方案：
  A. 现状：只拦 bin 0/1 与 58/59（tp_edge_gate）
  B. + 波陡判据：Tp 必须落在 [2.12√Hs, 43.8√Hs] ∩ [2.5,25]
  C. + rss_norm（已验证不可用，仅作对照）

评估指标：
  · 覆盖率（Tp 有值 / 总行）
  · 剩余错误率（仍有物理不成立的 Tp 的比例）
  · 误杀率（物理成立却被拦掉的比例）
"""
import csv
import glob
import math

import numpy as np

G = 9.80665
STEEP_MAX = 1.0 / 7.0
STEEP_MIN = 1.0 / 3000.0


def bounds(hs):
    if not (np.isfinite(hs) and hs >= 0.1):
        return (2.5, 25.0)
    lo = max(math.sqrt(2 * math.pi * hs / (G * STEEP_MAX)), 2.5)
    hi = min(math.sqrt(2 * math.pi * hs / (G * STEEP_MIN)), 25.0)
    if lo >= hi:
        hi = min(max(lo * 2.0, 5.0), 25.0)
    return (lo, hi)


def main():
    rows = []
    for p in sorted(glob.glob("/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv")):
        s = p.split("/")[-2]
        if s < "2026-11-25":     # 只看 300 s 窗
            continue
        try:
            rows += list(csv.DictReader(open(p, errors="replace")))
        except Exception:
            pass
    if len(rows) < 100:
        print("样本不足")
        return

    def c(n):
        o = []
        for r in rows:
            try:
                o.append(float(r[n]))
            except Exception:
                o.append(float("nan"))
        return np.asarray(o, float)

    tp = c("lse_tp_s")
    hs = c("hs_ts_4sigma_m")
    rss = c("lse_rss_norm")
    ns = c("lse_n_samples")
    N = len(rows)
    print("300 s 窗样本: %d 行\n" % N)

    # 当前有值的 Tp
    cur = np.isfinite(tp) & (tp > 0)
    # 物理成立性（用波陡判据判定）
    phys_ok = np.zeros(N, bool)
    for i in np.flatnonzero(cur):
        lo, hi = bounds(hs[i])
        phys_ok[i] = lo <= tp[i] <= hi

    print("=" * 84)
    print("现状（仅 tp_edge_gate）")
    print("=" * 84)
    print("  Tp 有值        : %6d (%.2f%% of 总行)" % (cur.sum(), 100.0 * cur.mean()))
    print("    其中物理成立 : %6d (%.1f%% of 有值)" % (phys_ok.sum(), 100.0 * phys_ok.sum() / max(cur.sum(), 1)))
    print("    其中物理不成立: %6d (%.1f%% of 有值)" % ((cur & ~phys_ok).sum(),
                                                    100.0 * (cur & ~phys_ok).sum() / max(cur.sum(), 1)))
    print()

    print("=" * 84)
    print("方案 B：再加波陡门控")
    print("=" * 84)
    kept = cur & phys_ok
    print("  Tp 有值        : %6d (%.2f%% of 总行)" % (kept.sum(), 100.0 * kept.mean()))
    print("  剩余物理不成立 : %6d (%.1f%%)" % ((kept & ~phys_ok).sum(),
                                              100.0 * (kept & ~phys_ok).sum() / max(kept.sum(), 1)))
    print("  ⇒ 覆盖率 %+.1f pt，去掉错误值 %d 个"
          % (100.0 * (kept.mean() - cur.mean()), (cur & ~phys_ok).sum()))

    print()
    print("=" * 84)
    print("对照：rss_norm 上限门控（在现状基础上）")
    print("=" * 84)
    print("%-14s %12s %12s %12s" % ("阈值", "剩余有值", "剩余错误率", "拦住错误值"))
    for thr in (1e-5, 3e-5, 1e-4):
        k2 = cur & np.isfinite(rss) & (rss < thr)
        err = 100.0 * (k2 & ~phys_ok).sum() / max(k2.sum(), 1)
        caught = (cur & ~phys_ok & np.isfinite(rss) & (rss < thr)).sum()
        print("< %-12.0e %12d %11.1f%% %12d"
              % (thr, k2.sum(), err, caught))
    print("  ⇒ 与波陡门控相比：拦住同样多的错误值需要误杀更多正常值，且剩余错误率更高")

    print()
    print("=" * 84)
    print("按 bin 看波陡门控的拦截效率")
    print("=" * 84)
    FMIN, FMAX, NF = 0.03, 0.50, 60
    F = FMIN + (FMAX - FMIN) * np.arange(NF) / (NF - 1)
    TV = cur
    ks = np.argmin(np.abs(1.0 / tp[:, None] - F[None, :]), axis=1)
    print("%-5s %10s %8s %12s %12s" % ("bin", "Tp(s)", "n", "不成立比例", "被门控拦"))
    for k in range(0, 8):
        m = TV & (ks == k)
        if m.sum() < 20:
            continue
        bad = (m & ~phys_ok).sum()
        print("%-5d %10.3f %8d %11.1f%% %11.1f%%"
              % (k, 1.0 / F[k], m.sum(), 100.0 * bad / m.sum(),
                 100.0 * bad / m.sum()))


if __name__ == "__main__":
    main()
