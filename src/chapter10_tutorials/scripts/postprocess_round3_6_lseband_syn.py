#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.6 lse 分带 Tp 精度：合成点云离线验证（在线分带值未发布、原始点云未记录）。

合成流程（与生成器同构）：
- Ochi 双峰：λ1=1.5/λ2=3.0、Hs1=Hs√0.65（风浪 Tp1=5.1√Hs）、Hs2=Hs√0.35（涌浪 Tp2=2·Tp1）、dir=45°；
- 分量叠加：每峰 40 分量，ω∈[0.45ωp, 3.2ωp]，a_i=√(2 S(ω_i) Δω)，随机相位；
- 观测：每帧 4 点随机撒于 r=1.5 m 圆盒（圆心 0,0），40 Hz × 330 s，z=Σa sin(ωt−k(x cosθ+y sinθ)+φ)；
- estimate_lse_spectrum(window=300) → tp_swell_s / tp_wind_s / tp_s / tp_s_interp / hm0 / θ / Tm01。

真值：Tp1/Tp2 解析；Tm01_true、Hs 由解析谱矩积分。
输出：wave_eval/r36_lseband_syn.csv。
"""
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
from wave_reconstruction_method_lse_spec import estimate_lse_spectrum  # noqa: E402

G = 9.81
DIR_TRUE = 45.0
FRAC2, TP_RATIO, LAM1, LAM2 = 0.35, 2.0, 1.5, 3.0
NC = 40            # 每峰分量数
FS = 40.0          # 帧 Hz
DUR = 330.0        # s
R_BOX = 1.5
OUT = "/home/ouc/catkin_ws/wave_eval/r36_lseband_syn.csv"


def ochi_omega(om, hs_i, tp_i, lam):
    from math import gamma, pi
    wp = 2.0 * math.pi / tp_i
    return ((hs_i * hs_i / 4.0) * ((4.0 * lam + 1.0) / 4.0) ** lam / gamma(lam)
            * wp ** (4.0 * lam) * om ** (-(4.0 * lam + 1.0))
            * np.exp(-((4.0 * lam + 1.0) / 4.0) * (wp / om) ** 4))


def true_moments(hs):
    tp1 = 5.1 * math.sqrt(hs)
    tp2 = TP_RATIO * tp1
    hs1 = hs * math.sqrt(1.0 - FRAC2)
    hs2 = hs * math.sqrt(FRAC2)
    om = np.linspace(0.15, 12.0, 200000)
    S = ochi_omega(om, hs1, tp1, LAM1) + ochi_omega(om, hs2, tp2, LAM2)
    f = om / (2.0 * math.pi)
    Sf = S * 2.0 * math.pi
    m0 = float(np.trapz(Sf, f))
    m1 = float(np.trapz(f * Sf, f))
    return tp1, tp2, (m0 / m1 if m1 > 0 else float("nan"))


def synthesize(hs, seed):
    """返回 (N,4) 样本 [t,x,y,z]，与生成器同构的分量叠加。"""
    rng = np.random.RandomState(seed)
    tp1 = 5.1 * math.sqrt(hs)
    tp2 = TP_RATIO * tp1
    peaks = [(hs * math.sqrt(1.0 - FRAC2), tp1, LAM1),
             (hs * math.sqrt(FRAC2), tp2, LAM2)]
    th = math.radians(DIR_TRUE)
    ct, st = math.cos(th), math.sin(th)
    amps, omegas, phis = [], [], []
    for hs_i, tp_i, lam in peaks:
        wp = 2.0 * math.pi / tp_i
        om = np.linspace(0.45 * wp, 3.2 * wp, 4000)
        S = ochi_omega(om, hs_i, tp_i, lam)
        # 等能量分量划分（生成器 ochi_equal_energy 同思路）：按累积能量分位取分量频率
        cum = np.cumsum(S)
        cum = cum / cum[-1]
        q = (np.arange(NC) + 0.5) / NC
        om_c = np.interp(q, cum, om)
        dE = (hs_i * hs_i / 16.0) / NC      # 每分量等能量（总 ∫S dω = hs_i²/16）
        a = math.sqrt(2.0 * dE)             # 分量振幅：a²/2 = 分量能量
        amps.extend([a] * NC)
        omegas.extend(om_c.tolist())
        phis.extend(rng.uniform(0, 2 * math.pi, NC).tolist())
    amps = np.asarray(amps)
    omegas = np.asarray(omegas)
    ks = omegas ** 2 / G
    nfr = int(DUR * FS)
    out = np.zeros((nfr * 4, 4), dtype=np.float64)
    t0 = rng.uniform(0, 1e3)
    row = 0
    # 每帧独立随机撒点（同帧 4 点共享 t；帧间独立 x,y）
    xy = rng.uniform(-R_BOX, R_BOX, (nfr, 4, 2))
    for i in range(nfr):
        t = t0 + i / FS
        for j in range(4):
            x, y = xy[i, j]
            ph = omegas * t - ks * (x * ct + y * st) + phis
            z = float(np.dot(amps, np.sin(ph)))
            out[row] = (t, x, y, z)
            row += 1
    return out


def main():
    rows = []
    print("== lse 分带 Tp 合成验证（每档 2 种子；真值 Tp1=5.1√Hs、Tp2=2Tp1）==")
    for hs in (4.0, 3.0, 2.0, 1.0, 0.5):
        tp1_t, tp2_t, tm01_t = true_moments(hs)
        for seed in (1, 2):
            s = synthesize(hs, seed)
            r = estimate_lse_spectrum(s, window_sec=300.0)
            rows.append(dict(
                hs_true=hs, seed=seed,
                tp1_true=tp1_t, tp2_true=tp2_t, tm01_true=tm01_t,
                tp_wind_lse=r["tp_wind_s"], tp_swell_lse=r["tp_swell_s"],
                tp_allband=r["tp_s"], tp_interp=r["tp_s_interp"],
                hm0_lse=r["hm0_m"], tm01_lse=r["tm01_s"],
                theta_lse=r["dir_deg"], rss=r["rss_norm"]))
        for r in rows[-2:]:
            print("Hs=%.1f s%d: Tp_wd=%.2f(真%.2f, e%+.2f)  Tp_sw=%.2f(真%.2f, e%+.2f)  "
                  "Tp全带=%.2f  Tm01=%.2f(真%.2f, %+.1f%%)  Hm0=%.2f(%+.1f%%)  θ=%.2f rss=%.1e" % (
                      r["hs_true"], r["seed"], r["tp_wind_lse"], r["tp1_true"],
                      r["tp_wind_lse"] - r["tp1_true"], r["tp_swell_lse"], r["tp2_true"],
                      r["tp_swell_lse"] - r["tp2_true"], r["tp_allband"], r["tm01_lse"],
                      r["tm01_true"], (r["tm01_lse"] / r["tm01_true"] - 1) * 100,
                      r["hm0_lse"], (r["hm0_lse"] / r["hs_true"] - 1) * 100,
                      r["theta_lse"], r["rss"]))
    with open(OUT, "w") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow(r)
    # 分带命中率汇总
    print("-- 分带命中率（|e|≤1 s / ≤df 分辨率）--")
    for key, tk in (("tp_wind_lse", "tp1_true"), ("tp_swell_lse", "tp2_true")):
        es = [abs(r[key] - r[tk]) for r in rows if r[key] == r[key]]
        hit1 = sum(1 for e in es if e <= 1.0)
        print("%s: ≤1 s %d/%d, 中位|e|=%.2f s" % (key, hit1, len(es), float(np.median(es))))
    print("-> %s" % OUT)


if __name__ == "__main__":
    main()
