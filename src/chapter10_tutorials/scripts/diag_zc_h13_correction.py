#!/usr/bin/env python3
"""ZC H1/3 解析修正验证：H1/3_corr = H1/3 / (c_int · k_box)。

c_int = 零上跨口径本征系数（理想解析信号标定 ≈ 0.915）
k_box = 探针 ±r 方形盒平均低通因子（由实测集合谱 + 波向算出）
"""
import csv
import glob
import math
import os
import sys

import numpy as np

SRC = "/home/ouc/catkin_ws/src/chapter10_tutorials/src"
sys.path.insert(0, SRC)
from wave_reconstruction_method_probe_grid import (  # noqa: E402
    box_lowpass_factor, zc_h13_intrinsic_factor,
)

EV = "/home/ouc/catkin_ws/wave_eval"
PREF = "r26_20261015_044755"
LO, HI = 350.0, 880.0
CONDS = {"c1": (4.0, 5.0), "c2": (4.0, 45.0), "c3": (4.0, 90.0),
         "c4": (0.5, 45.0), "c5": (1.0, 45.0), "c6": (2.0, 45.0), "c7": (3.0, 45.0)}
RADIUS = 2.0


def load_spectrum(path, lo=LO, hi=HI):
    """→ (freqs, S) 或 None。"""
    if not os.path.exists(path):
        return None
    rows = list(csv.reader(open(path)))
    acc = []
    df = None
    t0 = None
    for r in rows[1:]:
        n = (len(r) - 9) // 2
        if n < 16 or len(r) != 9 + 2 * n:
            continue
        try:
            d = np.array([float(x) for x in r[9:9 + 2 * n]])
            t = float(r[0]) / 1e9
        except ValueError:
            continue
        if t0 is None:
            t0 = t
        if not (lo <= t - t0 < hi):
            continue
        if df is None:
            df = float(d[1] - d[0])
        acc.append((d[:n], d[n:]))
    if not acc or df is None or df <= 0:
        return None
    fmax = min(a[0][-1] for a in acc)
    grid = np.arange(0.0, fmax + 1e-9, df)
    Sm = np.zeros_like(grid)
    for fr, S in acc:
        Sm += np.interp(grid, fr, S)
    return grid, Sm / float(len(acc))


def med(path, key, lo=LO, hi=HI):
    """读 series.csv 某列在窗内的中位（后 2/3）。"""
    if not os.path.exists(path):
        return float("nan")
    with open(path) as f:
        rows = list(csv.DictReader(f))
    t0 = float(rows[0]["t_sec"])
    v = []
    for x in rows:
        if not (lo <= float(x["t_sec"]) - t0 < hi):
            continue
        if x.get(key) in ("", "nan"):
            continue
        v.append(float(x[key]))
    a = np.array(v)
    a = a[len(a) // 3:] if a.size > 3 else a
    return float(np.median(a)) if a.size else float("nan")


def main():
    c_int = zc_h13_intrinsic_factor()
    print("=" * 104)
    print(f"ZC H1/3 解析修正验证：H1/3_corr = H1/3 / (c_int · k_box)，c_int={c_int:.4f}")
    print("=" * 104)
    print(f"{'工况':<7s}{'Hs':>5s}{'θ°':>4s}{'H1/3':>8s}{'H13/Hs':>8s}"
          f"{'H1/3_每探针?':>12s}{'k_box':>8s}{'修正后':>8s}{'修正误差%':>10s}{'原误差%':>9s}")
    raw_err, cor_err, kbs = [], [], []
    for cid in sorted(CONDS):
        hs, dtrue = CONDS[cid]
        for L in (50, 45, 40, 35, 30):
            base = f"{PREF}_{cid}_area_L{L}"
            ser = f"{EV}/{base}_series.csv"
            if not os.path.exists(ser):
                continue
            h13 = med(ser, "zc_h13_m")
            sp = load_spectrum(f"{EV}/{base}_probe_grid_spectrum.csv")
            if not np.isfinite(h13) or sp is None:
                continue
            kb = box_lowpass_factor(sp[0], sp[1], RADIUS, dtrue)
            if kb is None:
                continue
            corr = h13 / (c_int * kb)
            e0 = (h13 / hs - 1) * 100
            e1 = (corr / hs - 1) * 100
            raw_err.append(e0)
            cor_err.append(e1)
            kbs.append(kb)
            if L == 50:
                print(f"{cid:<7s}{hs:>5.1f}{dtrue:>4.0f}{h13:>8.3f}{h13/hs:>8.3f}"
                      f"{'-':>12s}{kb:>8.4f}{corr:>8.3f}{e1:>+10.1f}{e0:>+9.1f}")
    raw = np.array(raw_err); cor = np.array(cor_err); kb = np.array(kbs)
    print()
    print(f"  35 格汇总：原始 |误差| 中位 {np.median(np.abs(raw)):.2f}%"
          f"（中位偏差 {np.median(raw):+.2f}%）")
    print(f"             修正 |误差| 中位 {np.median(np.abs(cor)):.2f}%"
          f"（中位偏差 {np.median(cor):+.2f}%）"
          f"  ≤5% 占 {100*np.mean(np.abs(cor)<=5):.0f}%"
          f"  ≤10% 占 {100*np.mean(np.abs(cor)<=10):.0f}%")
    print(f"  k_box 范围 {kb.min():.4f} … {kb.max():.4f}  (r={RADIUS} m)")

    print()
    print("=" * 104)
    print("对照：改用同序列 4σ 口径（= zc_hs_ts，已实现）")
    print("=" * 104)
    ts_err = []
    for cid in sorted(CONDS):
        hs, _ = CONDS[cid]
        for L in (50, 45, 40, 35, 30):
            ser = f"{EV}/{PREF}_{cid}_area_L{L}_series.csv"
            if not os.path.exists(ser):
                continue
            v = med(ser, "hs_4sigma_ts_m")
            if np.isfinite(v):
                ts_err.append((v / hs - 1) * 100)
    ts = np.array(ts_err)
    print(f"  35 格：中位偏差 {np.median(ts):+.2f}%  |误差| 中位 {np.median(np.abs(ts)):.2f}%"
          f"  ≤5% 占 {100*np.mean(np.abs(ts)<=5):.0f}%  ≤10% 占 {100*np.mean(np.abs(ts)<=10):.0f}%")
    print("  （4σ 口径无需 c_int/k_box 常数；残余为链路其他环节）")

    print()
    print("=" * 104)
    print("灵敏度：探针半径 r 对 k_box 的影响（低海况最敏感）")
    print("=" * 104)
    print(f"{'工况':<7s}{'Hs':>5s}" + "".join(f"{'r=%.1f'%r:>9s}" for r in (0.5, 1.0, 1.5, 2.0, 3.0)))
    for cid in sorted(CONDS):
        hs, dtrue = CONDS[cid]
        sp = load_spectrum(f"{EV}/{PREF}_{cid}_area_L50_probe_grid_spectrum.csv")
        if sp is None:
            continue
        row = ""
        for r in (0.5, 1.0, 1.5, 2.0, 3.0):
            kb = box_lowpass_factor(sp[0], sp[1], r, dtrue)
            row += f"{(kb-1)*100:>+8.1f}%"
        print(f"{cid:<7s}{hs:>5.1f}{row}")


if __name__ == "__main__":
    main()
