#!/usr/bin/env python3
"""R6.28 三个 Tp 口径的精度对比（用户澄清后的正确版本）。

用户问的是：UDP 用的 `tp_spec` 与**十口径中的两个 Tp**相比精度如何。
十口径里的两个周期口径是：
  · 集合谱 Tp   → CSV `pg_tp_spec_s`   （/wave/probe_grid_params[1]）
  · LSE 谱 Tp   → CSV `lse_tp_s`        （/wave/lse_spectrum[3]）
而 UDP 用的 `snap.tp_spec` = `t_p_spec_fused` = CSV **`zc_tp_spec_s`**
（`/wave/params_zc[1]`，探针谱集合谱峰；这是第三个口径，也是十口径表中
 「周期」栏的 ZC 谱峰那一路）。

⚠ 没有外部真值（无实测标定浪高/周期），因此无法算绝对误差。
可行判据：
  A. 物理自洽性 —— Tp 是否落在波陡允许域 [S∈(1/3000, 1/7)]，越界率越低越好
  B. 与 Tm01 的自洽 —— 物理上 Tp > Tm01（谱峰周期 > 平均周期），Tp/Tm01<1 的比例越低越好
  C. 稳定性 —— 滑动窗口内变异系数 CV
  D. 覆盖率 —— 有效样本占比（出数率）
  E. 两两一致性 —— 中位偏差 / Pearson r

用法：
    python3 tools/compare_tp_three.py
    python3 tools/compare_tp_three.py --session 2026-11-25_180901
"""
import csv
import glob
import math
import os
import sys

import numpy as np

G = 9.80665
STEEP_MAX = 1.0 / 7.0      # 近破碎
STEEP_MIN = 1.0 / 3000.0   # 极平缓涌浪


def tp_bounds(hs):
    """R6.27 波陡判据（与代码 _tp_hs_bounds 一致）。"""
    if not (np.isfinite(hs) and hs >= 0.1):
        return (2.5, 25.0)
    lo = max(math.sqrt(2 * math.pi * hs / (G * STEEP_MAX)), 2.5)
    hi = min(math.sqrt(2 * math.pi * hs / (G * STEEP_MIN)), 25.0)
    if lo >= hi:
        hi = min(max(lo * 2.0, 5.0), 25.0)
    return (lo, hi)


def load_rows(pattern):
    rows = []
    for p in sorted(glob.glob(pattern)):
        sess = p.split("/")[-2]
        try:
            for r in csv.DictReader(open(p)):
                r["_sess"] = sess
                rows.append(r)
        except Exception:
            continue
    return rows


def col(rows, name):
    out = []
    for r in rows:
        try:
            v = float(r[name])
        except Exception:
            v = float("nan")
        out.append(v)
    return np.asarray(out, dtype=float)


def eval_caliber(name, tp, hs, tm01=None, cv_win=30):
    """对单个 Tp 口径算全部判据。"""
    fin = np.isfinite(tp) & (tp > 0)
    n = int(fin.sum())
    if n < 50:
        return dict(name=name, n=n, cov=100.0 * fin.mean(), note="样本不足")

    # A. 波陡越界率
    lo = np.array([tp_bounds(h)[0] for h in hs])
    hi = np.array([tp_bounds(h)[1] for h in hs])
    bad_steep = float(np.mean((tp[fin] < lo[fin]) | (tp[fin] > hi[fin])))

    # B. Tp/Tm01 < 1 的比例
    bad_tm = float("nan")
    med_ratio = float("nan")
    if tm01 is not None:
        m = fin & np.isfinite(tm01) & (tm01 > 0)
        if m.sum() > 50:
            r = tp[m] / tm01[m]
            bad_tm = float(np.mean(r < 1.0))
            med_ratio = float(np.median(r))

    # C. 滚动 CV（逐窗口相对标准差）
    g = tp[fin]
    cvs = []
    for i in range(0, g.size - cv_win + 1, cv_win):
        seg = g[i:i + cv_win]
        mu = float(np.median(seg))
        if mu > 1e-9:
            cvs.append(float(np.std(seg) / mu))
    cv = float(np.median(cvs)) if cvs else float("nan")

    return dict(name=name, n=n, cov=100.0 * fin.mean(),
                med=float(np.median(g)),
                iqr=float(np.percentile(g, 75) - np.percentile(g, 25)),
                bad_steep=100.0 * bad_steep,
                bad_tm=(100.0 * bad_tm) if np.isfinite(bad_tm) else float("nan"),
                tm_ratio=med_ratio,
                cv=(100.0 * cv) if np.isfinite(cv) else float("nan"))


def cmp_pair(a, b, na, nb):
    m = np.isfinite(a) & np.isfinite(b) & (a > 0) & (b > 0)
    if m.sum() < 50:
        return None
    x, y = a[m], b[m]
    d = x - y
    r = float(np.corrcoef(x, y)[0, 1]) if x.size > 20 else float("nan")
    return dict(n=int(m.sum()),
                med_a=float(np.median(x)), med_b=float(np.median(y)),
                bias=float(np.median(d)),
                bias_pct=100.0 * float(np.median(d)) / max(float(np.median(y)), 1e-9),
                absd=float(np.median(np.abs(d))),
                relabsd=100.0 * float(np.median(np.abs(d) / np.maximum(np.abs(y), 1e-9))),
                r=r)


def main():
    sess = None
    if "--session" in sys.argv:
        sess = sys.argv[sys.argv.index("--session") + 1]
        pat = "/home/ouc/wave_data/csv/%s/wave_estimators_part000.csv" % sess
    else:
        pat = "/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv"

    rows = load_rows(pat)
    if not rows:
        print("无 CSV 数据: %s" % pat)
        return
    print("数据源: %s" % ("单会话 " + sess if sess else "全部会话"))
    print("样本: %d 行, %d 个会话" % (len(rows), len(set(r.get("_sess") for r in rows))))

    hs = col(rows, "hs_ts_4sigma_m")
    # R6.31：zc_tp_spec_s 列已删除（与 pg_tp_spec_s 同源、计算已合并）。
    # UDP 用的 snap.tp_spec 与 pg_tp_spec_s 是同一个数（R6.29 起复用），
    # 所以这里直接用 pg_tp_spec_s；旧 CSV 有该列时优先用旧列以保持可比。
    tp_udp = col(rows, "zc_tp_spec_s") if "zc_tp_spec_s" in (rows[0] if rows else {}) \
        else col(rows, "pg_tp_spec_s")
    tp_pg = col(rows, "pg_tp_spec_s")    # ← 十口径「集合谱 Tp」
    tp_lse = col(rows, "lse_tp_s")       # ← 十口径「LSE 谱 Tp」
    tm01 = col(rows, "lse_tm01_s")

    print()
    print("=" * 96)
    print("三个 Tp 口径的判据对比")
    print("=" * 96)
    res = [
        eval_caliber("UDP tp_spec (=集合谱 pg)", tp_udp, hs, tm01),
        eval_caliber("十口径 集合谱 Tp (pg_tp_spec_s)", tp_pg, hs, tm01),
        eval_caliber("十口径 LSE 谱 Tp (lse_tp_s)", tp_lse, hs, tm01),
    ]
    print("%-32s %7s %7s %8s %8s %9s %9s %8s"
          % ("口径", "n", "覆盖率", "中位Tp", "IQR", "波陡越界", "Tp<Tm01", "CV"))
    for r in res:
        if "note" in r:
            print("%-32s %7d %6.1f%%  %s" % (r["name"], r["n"], r["cov"], r["note"]))
            continue
        print("%-32s %7d %6.1f%% %8.3f %8.3f %8.1f%% %8.1f%% %7.1f%%"
              % (r["name"], r["n"], r["cov"], r["med"], r["iqr"],
                 r["bad_steep"], r["bad_tm"], r["cv"]))

    print()
    print("  说明：")
    print("    波陡越界 = Tp 落在 [2.12√Hs, 43.8√Hs]∩[2.5,25] 之外的比例（越低越好）")
    print("    Tp<Tm01 = 违反「谱峰周期 > 平均周期」的比例（越低越好）")
    print("    CV      = 30 样本窗口内 Tp 相对标准差的中位（越低越稳）")

    print()
    print("=" * 96)
    print("两两一致性")
    print("=" * 96)
    pairs = [
        (tp_udp, tp_pg, "UDP tp_spec", "集合谱 Tp"),
        (tp_udp, tp_lse, "UDP tp_spec", "LSE Tp"),
        (tp_pg, tp_lse, "集合谱 Tp", "LSE Tp"),
    ]
    print("%-14s vs %-12s %7s %9s %9s %9s %9s %8s"
          % ("A", "B", "n", "A中位", "B中位", "偏差", "相对差", "r"))
    for a, b, na, nb in pairs:
        c = cmp_pair(a, b, na, nb)
        if c is None:
            print("%-14s vs %-12s 样本不足" % (na, nb))
            continue
        print("%-14s vs %-12s %7d %9.3f %9.3f %+8.3f %8.1f%% %8.3f"
              % (na, nb, c["n"], c["med_a"], c["med_b"],
                 c["bias"], c["relabsd"], c["r"]))


if __name__ == "__main__":
    main()
