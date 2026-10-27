#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.10 审计第三阶段：实测集合谱 vs 波场线谱理论的能量分布定位。

对照（h30 例，逐格循环）：
  A. 实测中位谱（probe_grid_spectrum.csv，330–620 s，0.02–0.5 Hz 公共轴）
     按频段积分：涌浪带 0.035–0.07 / 风浪带 0.07–0.30 / 全带 0.03–0.50
  B. 波场线谱理论：10 根等幅线（风浪群 tp1±10% ×5 + 涌浪群 tp2±10% ×5，
     每线能量 hs²/16/10），理论 Hm0=Hs
  C. 能量守恒检查：实测 Hm0（全带积分）/ 真值 Hs → 丢失比例
  D. 丢失能量的频率定位：逐频段实测/理论比
输出 wave_eval/r10_energy.csv。
"""
import csv
import math
import os

import numpy as np

G = 9.81
LAM1, LAM2, FR, RATIO, NC = 1.5, 3.0, 0.35, 2.0, 10
OUTDIR = "/home/ouc/catkin_ws/wave_eval"
CELLS = ["h40", "h30", "h20", "h10", "h05"]
HS_TRUE = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
COMMON = np.arange(0.02, 0.5001, 0.001)
BANDS = {"swell": (0.035, 0.070), "wind": (0.070, 0.300), "all": (0.030, 0.500)}
OUT = "/home/ouc/catkin_ws/wave_eval/r10_energy.csv"


def ochi_omega(om, hs_i, tp_i, lam):
    from math import gamma, pi
    wp = 2 * math.pi / tp_i
    return (hs_i * hs_i / 4) * ((4 * lam + 1) / 4) ** lam / gamma(lam) \
        * wp ** (4 * lam) * om ** (-(4 * lam + 1)) \
        * np.exp(-((4 * lam + 1) / 4) * (wp / om) ** 4)


def line_energy(hs, tp1, tp2, seed=1):
    """10 根等幅线：返回 (线频率数组, 单线方差 hs²/16/10)。"""
    rng = np.random.RandomState(seed)
    hs1, hs2 = hs * math.sqrt(1 - FR), hs * math.sqrt(FR)
    freqs = []
    for hsi, tpi, lam in ((hs1, tp1, LAM1), (hs2, tp2, LAM2)):
        wp = 2 * math.pi / tpi
        om = np.linspace(0.45 * wp, 3.2 * wp, 4000)
        S = ochi_omega(om, hsi, tpi, lam)
        cum = np.cumsum(S); cum /= cum[-1]
        q = (np.arange(NC) + 0.5) / NC
        omc = np.interp(q, cum, om)
        freqs += [omc / (2 * math.pi) + rng.uniform(-0.002, 0.002)]  # 分位+微扰
    a2 = (hs * hs / 16) / (2 * NC)   # 单线方差 = a²/2
    return np.array(freqs).flatten(), a2


def median_spec(path):
    if not os.path.exists(path):
        return None
    stack, t0 = [], None
    for line in open(path):
        p = line.rstrip("\n").split(",")
        if len(p) < 21:
            continue
        try:
            t = int(p[0])
            vals = np.array([float(x) for x in p[9:]], dtype=np.float64)
        except ValueError:
            continue
        if vals.size < 4 or vals.size % 2:
            continue
        if t0 is None:
            t0 = t
        if 330.0 <= (t - t0) / 1e9 <= 620.0:
            nf = vals.size // 2
            fr, S = vals[:nf], vals[nf:]
            ok = (fr >= 0.02) & (fr <= 0.6)
            if ok.sum() > 8:
                stack.append(np.interp(COMMON, fr[ok], S[ok]))
    if len(stack) < 5:
        return None
    return np.median(np.vstack(stack), axis=0)


def band_e(freqs, S, lo, hi):
    m = (freqs >= lo) & (freqs <= hi)
    return float(np.trapz(S[m], freqs[m])) if m.sum() > 2 else float("nan")


def main():
    out = []
    print("== R3.10 第三阶段：实测谱 vs 线谱理论的能量分布定位（h30 例） ==")
    for c in CELLS:
        hs = HS_TRUE[c]
        tp1 = 5.1 * math.sqrt(hs)
        tp2 = 2.0 * tp1
        fl, a2 = line_energy(hs, tp1, tp2, seed=3)
        S = np.zeros_like(COMMON)
        for fk in fl:   # 线谱：单线方差散布到邻近 bin（δ 函数的离散表示）
            m = np.abs(COMMON - fk) <= 0.0025
            if m.any():
                S[m] += a2 / m.sum() / 0.002   # 近似 δ：单线方差 a² 摊到 ±2.5 mHz
        S_line = S
        m0_line = float(np.trapz(S_line, COMMON))
        S_med = median_spec(os.path.join(OUTDIR, "r38_20261024_113739_%s_probe_grid_spectrum.csv" % c))
        if S_med is None:
            print(c, "谱缺失")
            continue
        hm0_meas = 4.0 * math.sqrt(float(np.trapz(S_med, COMMON)))
        res = dict(cell=c, hs_true=hs, tp1=tp1, tp2=tp2,
                   hm0_meas=hm0_meas, hm0_line=4.0 * math.sqrt(max(m0_line, 0)))
        for bn, (lo, hi) in BANDS.items():
            res["E_meas_%s" % bn] = band_e(COMMON, S_med, lo, hi)
            res["E_line_%s" % bn] = band_e(COMMON, S_line, lo, hi)
        out.append(res)
        print("%s: 实测Hm0=%.3f 线谱Hm0=%.3f 真值=%.1f | 实测能量比(E_meas/E_line): "
              "swell=%.2f wind=%.2f all=%.2f" % (
                  c, res["hm0_meas"], res["hm0_line"], hs,
                  res["E_meas_swell"] / max(res["E_line_swell"], 1e-12),
                  res["E_meas_wind"] / max(res["E_line_wind"], 1e-12),
                  res["E_meas_all"] / max(res["E_line_all"], 1e-12)))
        # 频段能量占比（实测 vs 线谱理论）
        tot_m = res["E_meas_all"]; tot_l = res["E_line_all"]
        print("   占比: 实测 swell=%.0f%% wind=%.0f%% | 线谱理论 swell=%.0f%% wind=%.0f%%" % (
            100 * res["E_meas_swell"] / tot_m, 100 * res["E_meas_wind"] / tot_m,
            100 * 0.35, 100 * 0.65))
    with open(OUT.replace("r10_audit", "r10_energy"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        for r in out:
            w.writerow(r)
    print("-> %s" % OUT.replace("r10_audit", "r10_energy"))


if __name__ == "__main__":
    main()
