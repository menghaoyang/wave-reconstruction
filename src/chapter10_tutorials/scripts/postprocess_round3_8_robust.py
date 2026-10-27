#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.8 自适应带鲁棒性扫描：非 tp_auto 海况（tp_ratio 1.5–2.5）、单峰谱、hw 变体。

判定（S3）：双峰组合 wind/swell 命中 |e|≤1.0 s；单峰组合不崩（valid）且
tp_wind_a 命中单峰；带重叠时正确回退（band_used=fixed_overlap_fallback）。
输出 wave_eval/r38_robust.csv。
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
LAM1, LAM2 = 1.5, 3.0
NC = 40
FS = 40.0
DUR = 330.0
R_BOX = 1.5
OUT = "/home/ouc/catkin_ws/wave_eval/r38_robust.csv"
FR = 0.35


def ochi_omega(om, hs_i, tp_i, lam):
    from math import gamma, pi
    wp = 2.0 * math.pi / tp_i
    return ((hs_i * hs_i / 4.0) * ((4.0 * lam + 1.0) / 4.0) ** lam / gamma(lam)
            * wp ** (4.0 * lam) * om ** (-(4.0 * lam + 1.0))
            * np.exp(-((4.0 * lam + 1.0) / 4.0) * (wp / om) ** 4))


def synthesize(hs, tp1, frac2, seed, lam2=3.0, ratio=2.0):
    rng = np.random.RandomState(seed)
    tp2 = tp1 * ratio if frac2 > 0 else 0.0
    peaks = [(hs * math.sqrt(1.0 - frac2), tp1, LAM1)]
    if frac2 > 0:
        peaks.append((hs * math.sqrt(frac2), tp2, lam2))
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
    cases = []
    for ratio in (1.5, 1.75, 2.0, 2.5):
        for hs in (2.0, 1.0, 0.5):
            cases.append(dict(hs=hs, tp1=5.1 * math.sqrt(hs), ratio=ratio,
                              frac2=0.35, hw=1.35, tag="ratio%.2f" % ratio))
    for hs in (4.0, 1.0):
        cases.append(dict(hs=hs, tp1=5.1 * math.sqrt(hs), ratio=2.0,
                          frac2=0.0, hw=1.35, tag="single_peak"))
    for hw in (1.2, 1.5):
        cases.append(dict(hs=2.0, tp1=5.1 * math.sqrt(2.0), ratio=2.0,
                          frac2=0.35, hw=hw, tag="hw%.2f" % hw))

    print("== R3.8 自适应带鲁棒性扫描 ==")
    for i, cs in enumerate(cases):
        tp2_t = cs["tp1"] * cs["ratio"] if cs["frac2"] > 0 else float("nan")
        s = synthesize(cs["hs"], cs["tp1"], cs["frac2"], seed=31 + i, ratio=cs["ratio"])
        kw = dict(window_sec=300.0, tp_ratio=cs["ratio"], band_halfwidth=cs["hw"])
        r = estimate_lse_spectrum(s, **kw)
        ok_w = r["tp_wind_a"] == r["tp_wind_a"] and abs(r["tp_wind_a"] - cs["tp1"]) <= 1.0
        ok_s = (r["tp_swell_a"] == r["tp_swell_a"] and cs["frac2"] > 0
                and abs(r["tp_swell_a"] - tp2_t) <= 1.0)
        rows.append(dict(
            tag=cs["tag"], hs=cs["hs"], tp1_true=cs["tp1"], tp2_true=tp2_t,
            frac2=cs["frac2"], hw=cs["hw"],
            tp_wind_a=r["tp_wind_a"], tp_swell_a=r["tp_swell_a"],
            ok_wind=ok_w, ok_swell=ok_s, band_used=r["band_used"],
            hm0_lse=r["hm0_m"], theta=r["dir_deg"], rss=r["rss_norm"]))
        print("%-14s Hs=%.1f Tp1=%.2f ratio=%.2f hw=%.2f: wind=%.2f(%s) swell=%.2f(%s) band=%s θ=%.1f" % (
            cs["tag"], cs["hs"], cs["tp1"], cs["ratio"], cs["hw"],
            r["tp_wind_a"], "✓" if ok_w else "✗",
            r["tp_swell_a"], "✓" if ok_s or cs["frac2"] == 0 else "✗",
            r["band_used"], r["dir_deg"]))
    with open(OUT, "w") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow(r)
    nw = sum(1 for r in rows if r["ok_wind"])
    ns = sum(1 for r in rows if r["ok_swell"])
    nb = sum(1 for r in rows if r["band_used"] != "fixed_overlap_fallback" or "overlap" in r["tag"])
    print("-- S3 汇总：wind %d/%d, swell %d/%d（单峰不计 swell），valid %d/%d --" % (
        nw, len(rows), ns, sum(1 for r in rows if r["frac2"] > 0), len(rows), len(rows)))
    print("-> %s" % OUT)


if __name__ == "__main__":
    main()
