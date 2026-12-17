#!/usr/bin/env python3
"""R6.23 LSE Hm0 误差定标：噪声扣除系数 k 的精确标定。

背景（现场已确认）：
  · 现场 LSE Hm0 / 时域 4σ = 0.847 ⇒ **−15.3%**（p10 −28%、p90 −5.9%）
  · 现场每帧 z_std = 0.080 m，4σ = 0.2258 ⇒ σ_wave = 0.0564，波方差 0.00318
  · 单点噪声 σ_n ≈ 0.042 m ⇒ 噪声方差 0.00176
  · 反推 m0_used = 0.00233，而 m0_cell 应 ≈ 0.00494
  ⇒ 实际扣掉了 0.00261 = **1.48 × 噪声方差**

机理：`_estimate_point_noise` 用「逐帧平面拟合残差 / (n−3)」。但 40 m×3 m
视场里长波近似平面，残差里除真噪声外还含**真实亚平面波面** ⇒ σ_n² 系统性偏高
⇒ 过扣。

本脚本用**已知真值 + 已知噪声**的合成点云，扫 k ∈ [0, 1.2]，输出使 Hm0 误差
最小的 k，并给出不同海况下的稳定性。

用法：
    python3 tools/exp_lse_noise_k_calib.py
    python3 tools/exp_lse_noise_k_calib.py --hs 0.2 0.5 1.0 2.0
"""
import argparse
import math
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_reconstruction_method_lse_spec as L  # noqa: E402

G = 9.81


def make_cloud(hs=0.5, tp=8.0, tilt_deg=1.0, noise=0.042, n_pts=79,
               n_fr=600, dur=300.0, seed=1, th_deg=45.0, fov_x=40.0,
               fov_y=3.0, n_comp=9, rel_bw=0.07):
    """方向相干多分量随机波面 + 静态斜面 + 高斯单点测距噪声。

    与现场一致：79 点/帧（rows_budget=50000/628）× 600 帧 / 300 s。
    """
    rng = np.random.default_rng(seed)
    th = math.radians(th_deg)
    comps = []
    for _ in range(n_comp):
        f = rng.normal(1.0 / tp, rel_bw / tp)
        om = 2.0 * math.pi * f
        comps.append((om, om * om / G, rng.uniform(0, 2 * math.pi),
                      rng.normal()))
    T, X, Y, Z = [], [], [], []
    for i in range(n_fr):
        tt = i * dur / n_fr
        x = rng.uniform(0.0, fov_x, n_pts)
        y = rng.uniform(0.0, fov_y, n_pts)
        s = x * math.cos(th) + y * math.sin(th)
        T.append(np.full(n_pts, tt))
        X.append(x)
        Y.append(y)
        Z.append(sum(a * np.sin(om * tt - k * s + ph)
                     for om, k, ph, a in comps))
    Z = np.concatenate(Z)
    Z = Z / np.std(Z) * hs / 4.0           # 归一到 σ = Hs/4
    X, Y, T = np.concatenate(X), np.concatenate(Y), np.concatenate(T)
    Z = Z + math.tan(math.radians(tilt_deg)) * (X - fov_x / 2.0)
    if noise > 0:
        Z = Z + rng.normal(0.0, noise, Z.size)
    return np.column_stack([T + 1.7e9, X, Y, Z])


def run(smp, k_scale=1.0, **kw):
    """跑 LSE，把噪声扣除系数缩放 k_scale（1.0 = 现行为）。"""
    L._DIR_CACHE["t"] = -1e18
    L._DIR_CACHE["dir_deg"] = None
    base = dict(window_sec=300.0, dir_cache_enable=True,
                static_remove_cell_m=1.0, nf_max=60, sigma_enable=False,
                point_noise_remove=True, point_noise_scale=k_scale)
    base.update(kw)
    return L.estimate_lse_spectrum(smp, **base)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hs", nargs="+", type=float,
                    default=[0.2, 0.5, 1.0, 2.0])
    ap.add_argument("--ks", nargs="+", type=float,
                    default=[0.0, 0.3, 0.5, 0.674, 0.8, 1.0, 1.2])
    args = ap.parse_args()

    print("=" * 84)
    print("噪声扣除系数 k 定标（真值 Hs 已知，σ_n=0.042 m，79 点/帧×600 帧）")
    print("=" * 84)
    hdr = "%-8s" % "Hs" + "".join("%9s" % ("k=%.3f" % k) for k in args.ks)
    print(hdr)
    print("-" * len(hdr))
    best_glob = {}
    for hs in args.hs:
        smp = make_cloud(hs=hs, tp=max(4.0, 5.1 * math.sqrt(hs)),
                         tilt_deg=1.0, noise=0.042)
        row = "%-8.2f" % hs
        errs = []
        for k in args.ks:
            o = run(smp, k_scale=k)
            hm = o.get("hm0_m", float("nan"))
            e = hm / hs - 1.0 if np.isfinite(hm) else float("nan")
            errs.append(e)
            row += "%8.1f%%" % (100 * e) if np.isfinite(e) else "%9s" % "nan"
        print(row)
        # 该海况下误差绝对值最小的 k
        cand = [(abs(e), k) for e, k in zip(errs, args.ks) if np.isfinite(e)]
        if cand:
            _, kb = min(cand)
            best_glob[hs] = kb

    print("\n各海况最优 k：" +
          "  ".join("Hs=%.1f→%.3f" % (h, k) for h, k in best_glob.items()))
    if best_glob:
        ks = np.array(list(best_glob.values()))
        print("⇒ 建议 k = %.3f（中位）  范围 [%.3f, %.3f]"
              % (float(np.median(ks)), float(ks.min()), float(ks.max())))

    print("\n" + "=" * 84)
    print("附：噪声估计本身的偏差（用于解释为何过扣）")
    print("=" * 84)
    print("%-8s %12s %12s %10s" % ("Hs", "σ_n²_est", "σ_n²_true", "倍数"))
    for hs in args.hs:
        smp = make_cloud(hs=hs, tp=max(4.0, 5.1 * math.sqrt(hs)),
                         tilt_deg=1.0, noise=0.042)
        t, x, y, z = smp[:, 0], smp[:, 1], smp[:, 2], smp[:, 3]
        s2, _ = L._estimate_point_noise(t, x, y, z, min_pts=6)
        print("%-8.2f %12.5f %12.5f %10.2f×"
              % (hs, s2, 0.042 ** 2, s2 / 0.042 ** 2))


if __name__ == "__main__":
    main()
