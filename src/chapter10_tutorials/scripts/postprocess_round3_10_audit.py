#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.10 probe_grid 节点端到端合成复现：逐环节量化谱 Hm0 损伤（定位 ~11 pt）。

节点链路（wave_reconstruction.py → zc → _probe_spectrum）逐环节复现：
  L0 理想基线：均匀 5 Hz 固定点序列，理想 Parseval（4√方差）
  L1 +帧率抖动：帧间隔 ±20% 随机抖动（重建栈帧率波动）
  L2 +盒均值：每帧 4 随机位置均值（r=1.5 盒内均匀）
  L3 +np.interp 到 dt_ref=median(Δt)（_probe_spectrum 内部）
  L4 +段处理：120 s 无重叠（旧默认） vs 300 s+50% 重叠（R3.8 新默认）
真值：合成 Ochi 双峰已知 Hs。预期实测 h30 谱低估 ~−29%/序列层 ~−18%。
输出 wave_eval/r10_audit.csv。
"""
import math
import os
import sys

import numpy as np

G = 9.81
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src"))
from wave_reconstruction_method_probe_grid import _probe_spectrum  # noqa: E402

LAM1, LAM2, FR, RATIO, NC = 1.5, 3.0, 0.35, 2.0, 40
OUT = "/home/ouc/catkin_ws/wave_eval/r10_audit.csv"


def ochi_omega(om, hs_i, tp_i, lam):
    from math import gamma, pi
    wp = 2 * math.pi / tp_i
    return (hs_i * hs_i / 4) * ((4 * lam + 1) / 4) ** lam / gamma(lam) \
        * wp ** (4 * lam) * om ** (-(4 * lam + 1)) \
        * np.exp(-((4 * lam + 1) / 4) * (wp / om) ** 4)


def comps(hs, tp1, seed):
    rng = np.random.RandomState(seed)
    tp2 = tp1 * RATIO
    hs1, hs2 = hs * math.sqrt(1 - FR), hs * math.sqrt(FR)
    out = []
    for hsi, tpi, lam in ((hs1, tp1, LAM1), (hs2, tp2, LAM2)):
        wp = 2 * math.pi / tpi
        om = np.linspace(0.45 * wp, 3.2 * wp, 4000)
        S = ochi_omega(om, hsi, tpi, lam)
        cum = np.cumsum(S); cum /= cum[-1]
        q = (np.arange(NC) + 0.5) / NC
        omc = np.interp(q, cum, om)
        a = math.sqrt(2 * (hsi * hsi / 16) / NC)
        out += [(o, o * o / G, a, rng.uniform(0, 2 * math.pi)) for o in omc]
    return out


def welch_hm0(t, z, seg_sec, overlap):
    r = _probe_spectrum([[(float(ti), float(zi)) for ti, zi in zip(t, z)]],
                        3.3, 28.6, seg_sec=seg_sec, overlap=overlap)
    return r[0] if r else float("nan")


def main():
    fs_nom = 2.5          # 重建栈典型帧率（R3.4 修复后 2.5 Hz）
    dur = 640.0
    out_rows = []
    print("== R3.10 端到端合成复现：逐环节 Hm0（真值 Hs） ==")
    print("环节：L0 理想 → L1 帧抖动 → L2 盒均值 → L3 interp → L4 段处理(120旧/300新)")
    for hs, tp1 in ((3.0, 5.1 * math.sqrt(3.0)), (2.0, 5.1 * math.sqrt(2.0)),
                    (1.0, 5.1 * math.sqrt(1.0))):
        comp = comps(hs, tp1, seed=7)
        n = int(dur * fs_nom)
        t_ideal = np.arange(n) / fs_nom
        z_ideal = np.zeros(n)
        for om, k, a, ph in comp:
            z_ideal += a * np.sin(om * t_ideal - k * 0.8 + ph)   # 固定点
        hm0_ref = 4.0 * float(np.std(z_ideal))                    # L0：Parseval 理想

        # L1 帧率抖动：帧间隔 ±20%
        rng = np.random.RandomState(101)
        dt = (1.0 / fs_nom) * rng.uniform(0.8, 1.2, n)
        t_j = np.cumsum(dt); t_j -= t_j[0]
        z_j = z_ideal.copy()
        # L2 盒均值：每帧 4 随机位置均值（随机 δ，位置与斜率耦合）
        dlt = rng.uniform(-1.5, 1.5, (n, 4))
        z_box = np.zeros(n)
        for om, k, a, ph in comp:
            for j in range(4):
                z_box += (a / 4.0) * np.sin(om * t_j - k * dlt[:, j] + ph)
        # L3 interp 到 dt_ref（median Δt）
        dt_ref = float(np.median(np.diff(t_j)))
        tg = np.arange(t_j[0], t_j[-1], dt_ref)
        zi = np.interp(tg, t_j, z_box)
        # L4 段处理
        hm_old = welch_hm0(tg, zi, 120.0, 0.0)
        hm_new = welch_hm0(tg, zi, 300.0, 0.5)
        # 潮位线性趋势（模拟 +3 cm/100 s）对旧段的泄漏
        trend = 0.03 * tg / 100.0
        hm_old_trend = welch_hm0(tg, zi + trend, 120.0, 0.0)

        row = dict(hs_true=hs, hm0_ref=hm0_ref,
                   hm0_L1=welch_hm0(t_j, z_j, 300.0, 0.5),
                   hm0_L2=hm_new, hm0_L3_old=hm_old, hm0_L3_new=hm_new,
                   hm0_old_trend=hm_old_trend, hm0_L4_120=hm_old)
        e = lambda v: (v / hs - 1) * 100 if v == v else float("nan")
        print("Hs=%.1f 真Hm0=%.1f | L0=%+.1f%% L1=%+.1f%% L2=%+.1f%% "
              "| L3旧120=%+.1f%% L3新300=%+.1f%% | +趋势旧120=%+.1f%%" % (
                  hs, hm0_ref, e(row["hm0_ref"]), e(row["hm0_L1"]), e(row["hm0_L2"]),
                  e(hm_old), e(hm_new), e(hm_old_trend)))
        out_rows.append(row)

    with open(OUT, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out_rows[0].keys()))
        w.writeheader()
        for r in out_rows:
            w.writerow(r)
    print("-> %s" % OUT)


import csv  # noqa: E402

if __name__ == "__main__":
    main()
