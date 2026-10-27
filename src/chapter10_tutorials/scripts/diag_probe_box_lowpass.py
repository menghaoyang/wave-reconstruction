#!/usr/bin/env python3
"""探针盒平均（±2 m，4×4 m 方形）对 σ 的低通衰减——解析计算。

探针 z 取中心 ±r 方形窗内点的平均值（见 zc 模块的 mask），等效二维盒滤波：
      H(kx,ky) = sinc(kx·r)·sinc(ky·r)
对平面波分量，σ 衰减因子 = |H|；对多分量按能量加权：
      σ_box/σ_true = sqrt( Σ w_i |H(kx_i,ky_i)|² )
"""
import importlib.util
import math
import sys

import numpy as np

SRC = "/home/ouc/catkin_ws/src/chapter10_tutorials/src"
_spec = importlib.util.spec_from_file_location("_gen", f"{SRC}/wave_irregular_publisher_portable.py")
_gen = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_gen)

R = 2.0


def sinc(x):
    return 1.0 if abs(x) < 1e-12 else math.sin(x) / x


def box_factor(hs, theta_deg, r=R, n_comp=10):
    tp1 = 5.1 * math.sqrt(hs)
    comps = _gen.generate_ochi_components(
        hs=hs, tp=tp1, dir_deg=theta_deg, n_comp=n_comp,
        omega_min_f=0.5, omega_max_f=3.0, seed=42, equal_energy=True,
        tp2=2.0 * tp1, frac2=0.35, lam1=1.5, lam2=3.0,
    )
    th = math.radians(theta_deg)
    acc = []
    for amp, wl, period, d, ph in comps:
        k = 2.0 * math.pi / wl
        kx = k * math.cos(th)
        ky = k * math.sin(th)
        h = sinc(kx * r) * sinc(ky * r)
        acc.append((amp ** 2, h ** 2))
    e = np.array([a[0] for a in acc])
    h2 = np.array([a[1] for a in acc])
    return float(math.sqrt((e * h2).sum() / e.sum()))


def main():
    print("=" * 88)
    print("探针盒平均（±2.0 m 方形）对 σ 的低通衰减（解析，10 等能量分量）")
    print("=" * 88)
    print(f"{'Hs':>5s}{'θ°':>5s}{'σ_box/σ':>10s}{'衰减%':>9s}"
          f"{'λp1(m)':>9s}{'2r/λp1':>9s}   说明")
    for hs in (0.5, 1.0, 2.0, 3.0, 4.0):
        t45 = box_factor(hs, 45.0)
        t5 = box_factor(hs, 5.0)
        t90 = box_factor(hs, 90.0)
        lam = 9.81 * (5.1 * math.sqrt(hs)) ** 2 / (2 * math.pi)
        print(f"{hs:>5.1f}{45:>5d}{t45:>10.4f}{100*(t45-1):>+9.2f}"
              f"{lam:>9.1f}{2*R/lam:>9.3f}   θ=5°:{100*(t5-1):+.2f}%  θ=90°:{100*(t90-1):+.2f}%")

    print()
    print("=" * 88)
    print("与第 2.6 轮实测对照（时域 4σ 误差 = 盒平均衰减 + 残余）")
    print("=" * 88)
    meas = {  # (cell, hs, dir) -> 实测 4σ_ts 相对误差 %
        ("c1", 4.0, 5.0): -6.11, ("c2", 4.0, 45.0): -5.42, ("c3", 4.0, 90.0): -5.53,
        ("c7", 3.0, 45.0): -2.10, ("c6", 2.0, 45.0): -1.12,
        ("c5", 1.0, 45.0): -0.58, ("c4", 0.5, 45.0): -0.74,
    }
    print(f"{'工况':<6s}{'Hs':>5s}{'θ°':>5s}{'实测%':>9s}{'盒平均%':>10s}{'残余%':>9s}")
    for (cid, hs, d), e in meas.items():
        b = 100 * (box_factor(hs, d) - 1)
        print(f"{cid:<6s}{hs:>5.1f}{d:>5.0f}{e:>+9.2f}{b:>+10.2f}{e-b:>+9.2f}")

    print()
    print("=" * 88)
    print("若把探针半径 r 调小，盒平均衰减如何变化")
    print("=" * 88)
    print(f"{'Hs':>5s}" + "".join(f"{'r=%.1fm'%r:>10s}" for r in (1.0, 1.5, 2.0, 3.0)))
    for hs in (0.5, 1.0, 2.0, 4.0):
        row = "".join(f"{100*(box_factor(hs, 45.0, r=r)-1):>+9.2f}%" for r in (1.0, 1.5, 2.0, 3.0))
        print(f"{hs:>5.1f}{row}")

    print()
    print("=" * 88)
    print("对 ZC H1/3 的解析修正：H1/3 = 4σ_true · c_int · (σ_box/σ_true)")
    print("=" * 88)
    print("  c_int = 零上跨口径的本征系数：H1/3(top-1/3 的 trough-to-crest)/4σ")
    print("          理想解析信号（宽带 0.5–120 s, 20 Hz, N=10）实测 ≈ 0.909–0.927")
    print("          实测（第 2.6 轮，理想链路）: r=2 m 盒平均外 ≈ 0.915 均值")
    print()
    print(f"{'Hs':>5s}{'σ_box/σ':>10s}{'1/系数':>9s}   （仅盒平均，未含 c_int）")
    for hs in (0.5, 1.0, 2.0, 3.0, 4.0):
        b = box_factor(hs, 45.0)
        print(f"{hs:>5.1f}{b:>10.4f}{1.0/b:>9.4f}")


if __name__ == "__main__":
    main()
