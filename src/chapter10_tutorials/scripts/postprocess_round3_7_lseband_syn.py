#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.7 自适应带边界合成验证：5 档 × 2 种子，自适应带 vs 固定带 vs 解析真值。

合成同 R3.6 lseband_syn（Ochi 双峰、tp_auto=Tp1=5.1√Hs、Tp2=2Tp1、每帧随机撒点、
r=1.5 m 圆盒、40 Hz × 330 s）。成功标准 S1：自适应带 |e| ≤ 1.5 s 全 10 次。
输出 wave_eval/r37_lseband_syn.csv。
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
NC = 40
FS = 40.0
DUR = 330.0
R_BOX = 1.5
OUT = "/home/ouc/catkin_ws/wave_eval/r37_lseband_syn.csv"


def ochi_omega(om, hs_i, tp_i, lam):
    from math import gamma, pi
    wp = 2.0 * math.pi / tp_i
    return ((hs_i * hs_i / 4.0) * ((4.0 * lam + 1.0) / 4.0) ** lam / gamma(lam)
            * wp ** (4.0 * lam) * om ** (-(4.0 * lam + 1.0))
            * np.exp(-((4.0 * lam + 1.0) / 4.0) * (wp / om) ** 4))


def synthesize(hs, seed):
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
        cum = np.cumsum(S); cum = cum / cum[-1]
        q = (np.arange(NC) + 0.5) / NC
        om_c = np.interp(q, cum, om)
        a = math.sqrt(2.0 * (hs_i * hs_i / 16.0) / NC)
        amps.extend([a] * NC)
        omegas.extend(om_c.tolist())
        phis.extend(rng.uniform(0, 2 * math.pi, NC).tolist())
    amps = np.asarray(amps); omegas = np.asarray(omegas); ks = omegas ** 2 / G
    nfr = int(DUR * FS)
    out = np.zeros((nfr * 4, 4), dtype=np.float64)
    t0 = rng.uniform(0, 1e3)
    xy = rng.uniform(-R_BOX, R_BOX, (nfr, 4, 2))
    row = 0
    for i in range(nfr):
        t = t0 + i / FS
        for j in range(4):
            x, y = xy[i, j]
            ph = omegas * t - ks * (x * ct + y * st) + phis
            out[row] = (t, x, y, float(np.dot(amps, np.sin(ph))))
            row += 1
    return out


def main():
    rows = []
    print("== R3.7 自适应带合成验证（5 档 × 2 种子；真值 Tp1=5.1√Hs、Tp2=2Tp1）==")
    for hs in (4.0, 3.0, 2.0, 1.0, 0.5):
        tp1_t = 5.1 * math.sqrt(hs)
        tp2_t = TP_RATIO * tp1_t
        for seed in (1, 2):
            s = synthesize(hs, seed)
            r = estimate_lse_spectrum(s, window_sec=300.0)
            rows.append(dict(
                hs_true=hs, seed=seed, tp1_true=tp1_t, tp2_true=tp2_t,
                tp_wind_a=r["tp_wind_a"], tp_swell_a=r["tp_swell_a"],
                tp_wind_fix=r["tp_wind_fix"], tp_swell_fix=r["tp_swell_fix"],
                band_used=r["band_used"], tp1_est=r["tp1_est"],
                hm0_lse=r["hm0_m"], theta_lse=r["dir_deg"], rss=r["rss_norm"]))
        for r in rows[-2:]:
            print("Hs=%.1f s%d [band=%s tp1_est=%.2f]: wind_a=%.2f(e%+.2f) swell_a=%.2f(e%+.2f)"
                  " | fix: wd=%.2f sw=%.2f | Hm0=%+.1f%% θ=%.1f" % (
                      r["hs_true"], r["seed"], r["band_used"], r["tp1_est"],
                      r["tp_wind_a"], r["tp_wind_a"] - r["tp1_true"],
                      r["tp_swell_a"], r["tp_swell_a"] - r["tp2_true"],
                      r["tp_wind_fix"], r["tp_swell_fix"],
                      (r["hm0_lse"] / r["hs_true"] - 1) * 100, r["theta_lse"]))
    with open(OUT, "w") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow(r)
    print("-- 命中率（|e| ≤ 1.5 s，标准 S1）--")
    for key, tk in (("tp_wind_a", "tp1_true"), ("tp_swell_a", "tp2_true"),
                    ("tp_wind_fix", "tp1_true"), ("tp_swell_fix", "tp2_true")):
        es = [abs(r[key] - r[tk]) for r in rows if r[key] == r[key]]
        hit = sum(1 for e_ in es if e_ <= 1.5)
        print("%-12s: %d/%d  中位|e|=%.2f s" % (key, hit, len(es), float(np.median(es))))
    print("-> %s" % OUT)


if __name__ == "__main__":
    main()
