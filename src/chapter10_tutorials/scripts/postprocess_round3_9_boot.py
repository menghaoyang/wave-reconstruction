#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.9 lse 自举互证：分离集合谱误差的"输入序列层"与"谱链路层"贡献。

原理（R3.8 报告 §4.5 修复路径 3 的落地）：用 lse_spectrum 拟合出的每仓线性系数
(a_j, b_j) 重建**盒心均匀采样波面** ẑ(t)=Σ[a_j cos ω_j t + b_j sin ω_j t]
（u=0，模型在盒心的最优波面），再把 ẑ 喂给 probe_grid 的谱链路
（_probe_spectrum 同款 FFT/Hann/归一）得到 Hm0_pgd。

判读：Hm0_pgd ≈ Hm0_lse（Parseval 双路一致）→ **谱链路层无损**，probe_grid 的
低估全部来自"输入序列层"（每帧撒点位置随机的盒均值序列本身）；反之谱链路有损。
合成验证（Ochi 双峰已知真值）：Hm0_pgd vs Hm0_lse vs 真值三方对照。

输出 wave_eval/r39_boot.csv。
"""
import math
import os
import sys

import numpy as np

G = 9.81
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))
from wave_reconstruction_method_lse_spec import estimate_lse_spectrum  # noqa: E402
from wave_reconstruction_method_probe_grid import _probe_spectrum  # noqa: E402

LAM1, LAM2, FR, RATIO = 1.5, 3.0, 0.35, 2.0
NC = 40
OUT = "/home/ouc/catkin_ws/wave_eval/r39_boot.csv"


def ochi_omega(om, hs_i, tp_i, lam):
    from math import gamma, pi
    wp = 2 * math.pi / tp_i
    return (hs_i * hs_i / 4) * ((4 * lam + 1) / 4) ** lam / gamma(lam) \
        * wp ** (4 * lam) * om ** (-(4 * lam + 1)) \
        * np.exp(-((4 * lam + 1) / 4) * (wp / om) ** 4)


def synth_random_probe(hs, tp1, ratio, seed):
    """随机撒点盒均值序列（模拟 probe_grid 输入序列层）：每帧 4 随机位置取均值。"""
    rng = np.random.RandomState(seed)
    tp2 = tp1 * ratio
    hs1, hs2 = hs * math.sqrt(1 - FR), hs * math.sqrt(FR)
    comp = []
    for hsi, tpi, lam in ((hs1, tp1, LAM1), (hs2, tp2, LAM2)):
        wp = 2 * math.pi / tpi
        om = np.linspace(0.45 * wp, 3.2 * wp, 4000)
        S = ochi_omega(om, hsi, tpi, lam)
        cum = np.cumsum(S); cum /= cum[-1]
        q = (np.arange(NC) + 0.5) / NC
        omc = np.interp(q, cum, om)
        a = math.sqrt(2 * (hsi * hsi / 16) / NC)
        comp += [(o, o * o / G, a, rng.uniform(0, 2 * math.pi)) for o in omc]
    fs = 40.0
    nfr = int(640 * fs)
    t = np.arange(nfr) / fs
    z = np.zeros(nfr)
    for om, k, a, ph in comp:
        # 每帧随机位置 δ（r=1.5 盒），波面 = a sin(ω t − k δ + φ)
        dlt = rng.uniform(-1.5, 1.5, nfr)
        z += a * np.sin(om * t - k * dlt + ph)
    # 盒均值序列：每 10 帧（0.25 s）取 4 点均值 → 保留到帧级简化为逐帧随机 δ 已含
    return t, z


def synth_uniform_probe(hs, tp1, ratio, seed):
    """固定盒心均匀采样序列（"无撒点随机性"的对照输入）。"""
    rng = np.random.RandomState(seed)
    tp2 = tp1 * ratio
    hs1, hs2 = hs * math.sqrt(1 - FR), hs * math.sqrt(FR)
    comp = []
    for hsi, tpi, lam in ((hs1, tp1, LAM1), (hs2, tp2, LAM2)):
        wp = 2 * math.pi / tpi
        om = np.linspace(0.45 * wp, 3.2 * wp, 4000)
        S = ochi_omega(om, hsi, tpi, lam)
        cum = np.cumsum(S); cum /= cum[-1]
        q = (np.arange(NC) + 0.5) / NC
        omc = np.interp(q, cum, om)
        a = math.sqrt(2 * (hsi * hsi / 16) / NC)
        comp += [(o, o * o / G, a, rng.uniform(0, 2 * math.pi)) for o in omc]
    fs = 40.0
    nfr = int(640 * fs)
    t = np.arange(nfr) / fs
    z = np.zeros(nfr)
    for om, k, a, ph in comp:
        z += a * np.sin(om * t - k * 0.0 + ph)
    return t, z


def main():
    rows = []
    print("== R3.9 lse 自举互证：分离 输入序列层 vs 谱链路层 ==")
    for hs, tp1 in ((2.0, 5.1 * math.sqrt(2)), (1.0, 5.1 * math.sqrt(1.0)), (0.5, 5.1 * math.sqrt(0.5))):
        # 输入 A：随机撒点盒序列（probe_grid 同款输入序列层）
        t, z_rand = synth_random_probe(hs, tp1, RATIO, seed=41)
        # 输入 B：固定盒心均匀序列（无撒点随机性的对照）
        _, z_unif = synth_uniform_probe(hs, tp1, RATIO, seed=41)
        s = np.column_stack([t, np.zeros_like(t), np.zeros_like(t), z_rand])
        r = estimate_lse_spectrum(s, window_sec=600.0)
        a_c, b_c, f_line = r.get("a_coef"), r.get("b_coef"), r.get("f_line")
        if a_c is None:
            print("Hs=%.1f: lse invalid" % hs)
            continue
        # 自举重建盒心均匀波面
        that = np.arange(0.0, 600.0, 0.2)
        z_hat = np.zeros_like(that)
        for j in range(len(a_c)):
            z_hat += a_c[j] * np.cos(2 * math.pi * f_line[j] * that) \
                   + b_c[j] * np.sin(2 * math.pi * f_line[j] * that)
        series_hat = [[(float(ti), float(zi)) for ti, zi in zip(that, z_hat)]]
        r_pgd = _probe_spectrum(series_hat, 3.3, 28.6, seg_sec=300.0, overlap=0.5)
        # 对照：随机序列直接谱化（同链路）
        sr = [[(float(ti), float(zi)) for ti, zi in zip(t[::4], z_rand[::4])]]
        r_rand = _probe_spectrum(sr, 3.3, 28.6, seg_sec=300.0, overlap=0.5)
        row = dict(hs_true=hs, tp1_true=tp1,
                   hm0_lse=r["hm0_m"], hm0_pgd_boot=r_pgd[0] if r_pgd else float("nan"),
                   hm0_rand=r_rand[0] if r_rand else float("nan"),
                   tp_wind_boot=r_pgd[1] if r_pgd else float("nan"),
                   theta=r["dir_deg"])
        rows.append(row)
        d = r["hm0_pgd_boot"] if False else (row["hm0_pgd_boot"] - row["hm0_lse"])
        print("Hs=%.1f: Hm0_lse=%.3f | 自举谱化 Hm0_pgd=%.3f (Δ=%+.3f) | 随机序列直谱化 Hm0=%.3f (Δ=%+.3f) | θ=%.2f" % (
            hs, row["hm0_lse"], row["hm0_pgd_boot"], d,
            row["hm0_rand"], row["hm0_rand"] - row["hm0_lse"], r["dir_deg"]))
    with open(OUT, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow(r)
    print("-- 判读：|Hm0_pgd − Hm0_lse| 小 → 谱链路层无损（低估=输入序列层）；大 → 谱链路有损 --")
    dmax = max(abs(r["hm0_pgd_boot"] - r["hm0_lse"]) for r in rows)
    print("max|Δ| = %.4f m" % dmax)
    print("-> %s" % OUT)


import csv  # noqa: E402

if __name__ == "__main__":
    main()
