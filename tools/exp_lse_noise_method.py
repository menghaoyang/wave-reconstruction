#!/usr/bin/env python3
"""R6.23b 噪声估计方法对比：平面拟合残差 vs 帧内紧邻点一阶差分。

已确认的问题：
  `_estimate_point_noise` 用「逐帧平面拟合残差 / (n−3)」。但 40 m×3 m 视场里
  长波在空间上近似平面 ⇒ 残差里除真噪声外还含**真实亚平面波面** ⇒ σ_n² 高估
  1.9~7.7 倍（合成实测）⇒ 扣除时**过扣** ⇒ LSE Hm0 偏低 15~28%。

一阶差分法原理：
  同一帧内空间上**紧邻**的两点 (i, j)，其波面值近似可线性化：
      z_i − z_j ≈ (∇η·Δ) + (ε_i − ε_j)
  当 |Δ| 足够小使 (∇η·Δ) ≪ σ_n 时，Var(z_i − z_j) ≈ 2σ_n²。
  它只受**局部梯度**影响，不受大尺度波面污染 ⇒ 无系统性高估。

本脚本在已知真值的合成点云上对比两种估法，并给出各自对应的最优扣除系数 k。
"""
import math
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_reconstruction_method_lse_spec as L  # noqa: E402
from exp_lse_noise_k_calib import make_cloud  # noqa: E402


def est_noise_pair_diff(t, x, y, z, r_max=0.6, max_pairs=200000, seed=0):
    """帧内紧邻点一阶差分估噪声：Var(z_i − z_j)/2 = σ_n²。

    每帧内随机采样点对，只保留 |Δ| ≤ r_max 的对（波面差可线性化）。
    用 MAD 抗离群（真实波面偶有大梯度）。
    """
    tq = np.round(np.asarray(t, dtype=np.float64), 6)
    _, fid = np.unique(tq, return_inverse=True)
    x = np.asarray(x, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    z = np.asarray(z, dtype=np.float64)
    rng = np.random.default_rng(seed)
    diffs = []
    n_fr = int(fid.max()) + 1
    per_fr = max(1, int(max_pairs // max(n_fr, 1)))
    for k in range(n_fr):
        m = np.flatnonzero(fid == k)
        if m.size < 4:
            continue
        a = rng.integers(0, m.size, size=(per_fr, 2))
        ok = a[:, 0] != a[:, 1]
        a = a[ok]
        if a.size == 0:
            continue
        i, j = m[a[:, 0]], m[a[:, 1]]
        d2 = (x[i] - x[j]) ** 2 + (y[i] - y[j]) ** 2
        keep = d2 <= r_max * r_max
        if not keep.any():
            continue
        dz = z[i[keep]] - z[j[keep]]
        diffs.append(dz)
    if not diffs:
        return float("nan"), 0.0
    dz = np.concatenate(diffs)
    # MAD 抗离群（真实波面偶有大梯度）
    med = float(np.median(dz))
    mad = float(np.median(np.abs(dz - med)))
    s2 = (1.4826 * mad) ** 2 / 2.0
    return s2, float(np.sqrt(np.mean(dz ** 2)) / math.sqrt(2.0))


def main():
    print("=" * 88)
    print("噪声估计法对比（合成，真值已知，σ_n_true=0.042 m ⇒ σ_n²=0.001764）")
    print("=" * 88)
    print("%-6s %-8s %10s %10s %8s %10s %10s %8s"
          % ("Hs", "点/帧", "平面拟合", "一阶差分", "平面/真", "差分/真", "", ""))
    print("-" * 88)
    for hs in (0.2, 0.5, 1.0):
        for npts in (79, 300):
            smp = make_cloud(hs=hs, tp=max(4.0, 5.1 * math.sqrt(hs)),
                             tilt_deg=1.0, noise=0.042, n_pts=npts, n_fr=600)
            t, x, y, z = smp[:, 0], smp[:, 1], smp[:, 2], smp[:, 3]
            s2_pl, _ = L._estimate_point_noise(t, x, y, z, min_pts=6)
            s2_pd, _ = est_noise_pair_diff(t, x, y, z, r_max=0.6)
            true = 0.042 ** 2
            print("%-6.1f %-8d %10.5f %10.5f %8.2f× %10.2f×"
                  % (hs, npts, s2_pl, s2_pd, s2_pl / true, s2_pd / true))

    print("\n" + "=" * 88)
    print("用「一阶差分」估噪声后，k 定标（应显著优于平面拟合的 1.9~7.7× 高估）")
    print("=" * 88)
    ks = (0.0, 0.3, 0.5, 0.674, 0.8, 1.0)
    print("%-8s" % "Hs" + "".join("%9s" % ("k=%.2f" % k) for k in ks))
    print("-" * (8 + 9 * len(ks)))
    for hs in (0.2, 0.5, 1.0, 2.0):
        smp = make_cloud(hs=hs, tp=max(4.0, 5.1 * math.sqrt(hs)),
                         tilt_deg=1.0, noise=0.042, n_pts=79, n_fr=600)
        row = "%-8.2f" % hs
        for k in ks:
            L._DIR_CACHE["t"] = -1e18
            L._DIR_CACHE["dir_deg"] = None
            o = L.estimate_lse_spectrum(
                smp, window_sec=300.0, dir_cache_enable=True,
                static_remove_cell_m=1.0, nf_max=60, sigma_enable=False,
                point_noise_remove=True, point_noise_scale=k)
            hm = o.get("hm0_m", float("nan"))
            row += ("%8.1f%%" % (100 * (hm / hs - 1))) if np.isfinite(hm) \
                else "%9s" % "nan"
        print(row)

    print("\n注：若一阶差分估值接近真值（倍数 ≈1.0），则 k=1.0 即为正确扣除。")


if __name__ == "__main__":
    main()
