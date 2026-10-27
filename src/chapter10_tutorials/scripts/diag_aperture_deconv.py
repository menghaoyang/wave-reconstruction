#!/usr/bin/env python3
"""空间类估计量的孔径反卷积验证。

模型：2D 矩形窗 Lx×Ly 上，沿方向 θ 传播的平面波，其窗内样本方差的期望
      E[s²] = σ²·[1 − sinc²(π Lx cosθ/λ)·sinc²(π Ly sinθ/λ)]
对多分量谱按能量加权。反卷积因子 k_ap = √(Σ w_i·[1 − sinc²·sinc²])，
则 σ_corr = σ_meas / k_ap。

用实测集合谱 S(f) 与已知 θ 计算（可在线部署版），也给出用生成端已知配置的版本。
"""
import csv
import glob
import math
import os
import sys

import numpy as np

SRC = "/home/ouc/catkin_ws/src/chapter10_tutorials/src"
sys.path.insert(0, SRC)

EV = "/home/ouc/catkin_ws/wave_eval"
PREF = "r26_20261015_044755"
G = 9.81
LO, HI = 350.0, 880.0
CONDS = {"c1": (4.0, 5.0), "c2": (4.0, 45.0), "c3": (4.0, 90.0),
         "c4": (0.5, 45.0), "c5": (1.0, 45.0), "c6": (2.0, 45.0), "c7": (3.0, 45.0)}


def sinc(x):
    return 1.0 if abs(x) < 1e-12 else math.sin(x) / x


def load_spec_frames(path):
    if not os.path.exists(path):
        return []
    out = []
    with open(path) as f:
        rows = list(csv.reader(f))
    for r in rows[1:]:
        n = (len(r) - 9) // 2
        if n < 16 or len(r) != 9 + 2 * n:
            continue
        try:
            d = np.array([float(x) for x in r[9:9 + 2 * n]])
            t = float(r[0]) / 1e9
        except ValueError:
            continue
        out.append((t, d[:n], d[n:]))
    return out


def load_echo(path, nv):
    if not os.path.exists(path):
        return np.empty((0, nv + 1))
    out = []
    with open(path) as f:
        for r in csv.reader(f):
            if len(r) < nv + 3:
                continue
            try:
                out.append([float(r[0]) / 1e9] + [float(v) for v in r[-nv:]])
            except ValueError:
                continue
    return np.array(out) if out else np.empty((0, nv + 1))


def meas_sigma(path):
    """从 series.csv 读空间 4σ 与 SIG（取后 2/3）。"""
    if not os.path.exists(path):
        return float("nan"), float("nan")
    with open(path) as f:
        rows = list(csv.DictReader(f))
    def col(k):
        v = np.array([float(x[k]) for x in rows if x.get(k) not in ("", "nan")])
        return v[len(v) // 3:] if v.size > 3 else np.array([])
    ss = col("hs_4sigma_m")
    sg = col("sig_hs_m")
    return (float(np.median(ss)) if ss.size else float("nan"),
            float(np.median(sg)) if sg.size else float("nan"))


def k_ap_spectral(freqs, S, Lx, Ly, theta_deg, fmin=0.01, fmax=2.0):
    """由谱 S(f) 算孔径抑制因子 k_ap（= σ_meas/σ_true）。"""
    m = (freqs >= fmin) & (freqs <= fmax) & (S > 0)
    if not np.any(m):
        return float("nan")
    f = freqs[m]; s = S[m]
    df = float(f[1] - f[0]) if f.size > 1 else 1.0
    e = s * df                                   # 分量能量
    lam = G / (2.0 * math.pi * f ** 2)           # 深水波长 λ = gT²/2π = g/(2πf²)
    th = math.radians(theta_deg)
    cx = np.cos(th); cy = math.sin(th)
    a = np.pi * Lx * cx / lam
    b = np.pi * Ly * cy / lam
    sup = 1.0 - np.array([sinc(x) for x in a]) ** 2 * np.array([sinc(x) for x in b]) ** 2
    k2 = float((e * sup).sum() / e.sum())
    return math.sqrt(max(k2, 1e-9))


def process_cell(cid, hs, dtrue, scheme, L):
    """处理一个格子，返回 (ss, kap_nom, corr_nom, sg, sig_corr_nom, side)。"""
    base = f"{PREF}_{cid}_{scheme}_L{L}"
    if not os.path.exists(f"{EV}/{base}_series.csv"):
        return None
    # 实测孔径：探针外包盒（grid_stats 的 sqrt(area)）；标称用 x_min=1.0 ⇒ Lx=L-1
    gs = load_echo(f"{EV}/{base}_grid_stats.csv", 6)
    if gs.size:
        gsw = gs[(gs[:, 0] - gs[0, 0] >= LO) & (gs[:, 0] - gs[0, 0] < HI)]
    else:
        gsw = gs
    side = float(np.median(np.sqrt(gsw[:, 4]))) if gsw.size else float("nan")
    frames = load_spec_frames(f"{EV}/{base}_probe_grid_spectrum.csv")
    if not frames:
        return None
    f0 = frames[0][0]
    acc = []
    df = None
    for t, frx, S in frames:
        if not (LO <= t - f0 < HI):
            continue
        if df is None and frx.size > 2:
            df = float(frx[1] - frx[0])
        acc.append((frx, S))
    if not acc or df is None or df <= 0:
        return None
    # 各帧长度可能差 1 点（n=(len-9)/2 取整），统一重采样到公共频率栅格
    fmax = min(a[0][-1] for a in acc)
    grid = np.arange(0.0, fmax + 1e-9, df)
    Sm = np.zeros_like(grid)
    for frx, S in acc:
        Sm += np.interp(grid, frx, S)
    Sm /= float(len(acc))
    ss, sg = meas_sigma(f"{EV}/{base}_series.csv")
    kap = k_ap_spectral(grid, Sm, L - 1.0, L, dtrue)
    corr = ss / kap if ss and np.isfinite(kap) else float("nan")
    # SIG：先口径修正（2·A_sig = 0.7496·4σ ⇒ ×1/0.7496），再做孔径反卷积
    sig_corr = (sg / 0.7496) / kap if np.isfinite(sg) and np.isfinite(kap) else float("nan")
    return ss, kap, corr, sg, sig_corr, side, base


def main():
    print("=" * 100)
    print("空间类估计量的孔径反卷积验证（用实测集合谱 S(f) + 已知波向）")
    print("=" * 100)
    print(f"{'工况':<9s}{'L':>4s}{'Lx':>5s}{'Ly':>5s}{'θ°':>5s}"
          f"{'实测4σ':>8s}{'k_ap':>7s}{'反卷积后':>9s}{'原始误差':>9s}{'修正后':>9s}")
    res = []
    for cid in sorted(CONDS):
        hs, dtrue = CONDS[cid]
        for scheme in ("area", "fix"):
            for L in (50, 45, 40, 35, 30):
                if scheme == "fix" and L == 50:
                    continue
                got = process_cell(cid, hs, dtrue, scheme, L)
                if got is None:
                    continue
                ss, kap, corr, sg, sc, side, base = got
                if scheme == "area":
                    print(f"{cid:<9s}{L:>4d}{L-1.0:>5.1f}{float(L):>5.1f}{dtrue:>5.0f}"
                          f"{ss:>8.3f}{kap:>7.3f}{corr:>9.3f}"
                          f"{(ss/hs-1)*100:>+9.1f}{(corr/hs-1)*100:>+9.1f}")
                res.append({"cid": cid, "hs": hs, "L": L, "sch": scheme,
                            "ss": ss, "kap": kap, "corr": corr, "sg": sg, "sc": sc, "side": side})

    print()
    print("=" * 100)
    print("汇总（误差 = 估计/真值 − 1）")
    print("=" * 100)
    for sch in ("area", "fix"):
        g = [r for r in res if r["sch"] == sch and np.isfinite(r["corr"])]
        if not g:
            continue
        raw = np.array([r["ss"] / r["hs"] - 1 for r in g]) * 100
        cor = np.array([r["corr"] / r["hs"] - 1 for r in g]) * 100
        sg = np.array([r["sg"] / r["hs"] - 1 for r in g if np.isfinite(r["sg"])]) * 100
        sc = np.array([r["sc"] / r["hs"] - 1 for r in g if np.isfinite(r["sc"])]) * 100
        print(f"  {sch:<5s} n={len(g):2d}（标称孔径 Lx=L-1, Ly=L）")
        print(f"      空间4σ  原始 中位{np.median(raw):+7.2f}% |误差|中位{np.median(np.abs(raw)):6.2f}%"
              f"  →  修正 中位{np.median(cor):+6.2f}% |误差|中位{np.median(np.abs(cor)):5.2f}%"
              f"  ≤10% 占 {100*np.mean(np.abs(cor)<=10):3.0f}%  ≤5% 占 {100*np.mean(np.abs(cor)<=5):3.0f}%")
        if sc.size:
            print(f"      SIG     原始 中位{np.median(sg):+7.2f}% |误差|中位{np.median(np.abs(sg)):6.2f}%"
                  f"  →  修正 中位{np.median(sc):+6.2f}% |误差|中位{np.median(np.abs(sc)):5.2f}%"
                  f"  ≤10% 占 {100*np.mean(np.abs(sc)<=10):3.0f}%  ≤5% 占 {100*np.mean(np.abs(sc)<=5):3.0f}%")

    print()
    print("=== 逐工况（area）：原始误差% → 修正误差% ===")
    for cid in sorted(CONDS):
        g = sorted([r for r in res if r["cid"] == cid and r["sch"] == "area" and np.isfinite(r["corr"])],
                   key=lambda r: -r["L"])
        if not g:
            continue
        print(f"  {cid:<4s} 空间4σ " + " ".join(
            f"L{r['L']}:{100*(r['ss']/r['hs']-1):+.0f}→{100*(r['corr']/r['hs']-1):+.0f}" for r in g))
    print()
    print("=== 反卷积因子 k_ap 的域依赖性（area）===")
    for cid in sorted(CONDS):
        g = sorted([r for r in res if r["cid"] == cid and r["sch"] == "area"], key=lambda r: -r["L"])
        print(f"  {cid:<4s} " + " ".join(f"L{r['L']}:{r['kap']:.3f}" for r in g))
    print()
    print("  ★ SIG 修正 = 口径(×1/0.7496) + 孔径反卷积(÷k_ap)，两步都无需新增数据")


if __name__ == "__main__":
    main()
