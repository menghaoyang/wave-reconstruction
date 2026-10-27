#!/usr/bin/env python3
"""ZC H1/3 偏置来源诊断：用生成端精确复现 η(t)，逐项切断候选因素。

可控变量：频带上下界、帧率、分量数 N、谱形。
目标：把 -8%…-19% 的偏置分解到具体机制上。
"""
import importlib.util
import math
import sys

import numpy as np

SRC = "/home/ouc/catkin_ws/src/chapter10_tutorials/src"
sys.path.insert(0, SRC)

_spec = importlib.util.spec_from_file_location("_gen", f"{SRC}/wave_irregular_publisher_portable.py")
_gen = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_gen)

from wave_reconstruction_method_zc import _compute_probe_metrics  # noqa: E402

G = 9.81


def eta_series(hs, dir_deg, seed=42, n_comp=10, dur=600.0, fs=2.8, offset=(25.0, 25.0)):
    """按生成端分量在固定点合成 η(t)，采样 dur 秒 @ fs Hz。"""
    tp1 = 5.1 * math.sqrt(hs)
    comps = _gen.generate_ochi_components(
        hs=hs, tp=tp1, dir_deg=dir_deg, n_comp=n_comp,
        omega_min_f=0.5, omega_max_f=3.0, seed=seed, equal_energy=True,
        tp2=2.0 * tp1, frac2=0.35, lam1=1.5, lam2=3.0,
    )
    t = np.arange(0.0, dur, 1.0 / fs)
    x0, y0 = offset
    z = np.zeros_like(t)
    for amp, wl, period, d, ph in comps:
        k = 2.0 * math.pi / wl
        om = 2.0 * math.pi / period
        th = math.radians(d)
        z += amp * np.cos(k * (x0 * math.cos(th) + y0 * math.sin(th)) - om * t + ph)
    return t, z, [c[2] for c in comps]


def run_zc(t, z, pmin, pmax):
    r = _compute_probe_metrics(t, z, pmin, pmax, 0, 1.0, compute_spectrum=False)
    if r is None:
        return None
    h13, tp_zc, _, n_waves, _, mean_T = r
    return h13, n_waves, mean_T


def main():
    print("=" * 92)
    print("ZC H1/3 偏置分解（生成端离线复现，单点 η(t) @ 2.8 Hz，600 s）")
    print("=" * 92)
    print(f"{'Hs':>5s} {'真Hs':>7s} {'4σ真':>7s} {'H1/3':>7s} {'H13/Hs':>8s} "
          f"{'H13/4σ':>8s} {'n波':>5s} {'Tm':>6s}  分量周期(s)")

    rows = []
    for hs in (0.5, 1.0, 2.0, 3.0, 4.0):
        t, z, pers = eta_series(hs, 45.0)
        sigma = float(np.std(z - np.mean(z)))
        r = run_zc(t, z, 2.5, 20.0)      # 运行带
        r_wide = run_zc(t, z, 0.5, 120.0)  # 宽带（无过滤）
        if r is None:
            print(f"{hs:>5.1f}  无有效波")
            continue
        h13, nw, tm = r
        print(f"{hs:>5.1f} {hs:>7.3f} {4*sigma:>7.3f} {h13:>7.3f} {h13/hs:>8.3f} "
              f"{h13/(4*sigma):>8.3f} {nw:>5d} {tm:>6.2f}   "
              + " ".join(f"{p:.1f}" for p in sorted(pers)))
        if r_wide:
            h13w, nww, tmw = r_wide
            print(f"{'':>5s} {'':>7s} {'':>7s} {h13w:>7.3f} {h13w/hs:>8.3f} "
                  f"{h13w/(4*sigma):>8.3f} {nww:>5d} {tmw:>6.2f}   ← 宽带 0.5–120 s（无带过滤）")
        rows.append((hs, h13, 4 * sigma, h13 / hs, h13 / (4 * sigma)))

    print()
    print("=" * 92)
    print("因素 1：频带过滤（分量是否落在 [2.5, 20] s 内）")
    print("=" * 92)
    for hs in (0.5, 1.0, 2.0, 3.0, 4.0):
        t, z, pers = eta_series(hs, 45.0)
        out = [p for p in pers if p < 2.5 or p > 20.0]
        lost = 100.0 * len(out) / len(pers)
        print(f"  Hs={hs:<4.1f} 带外分量 {len(out):2d}/{len(pers)} （{lost:4.0f}% 能量）: "
              f"{' '.join('%.2f'%p for p in sorted(out)) if out else '无'}"
              f"  ⇒ σ 应降 {100*(1-math.sqrt(1-lost/100)):+.1f}%")

    print()
    print("=" * 92)
    print("因素 2：N 分量数（等能量离散 → 有效带宽/谱线数）")
    print("=" * 92)
    print(f"{'Hs':>5s} {'N':>4s} {'h13':>7s} {'H13/Hs':>8s} {'H13/4σ':>8s} {'n波':>5s}")
    for hs in (0.5, 4.0):
        for nc in (10, 30, 100, 400):
            t, z, _ = eta_series(hs, 45.0, n_comp=nc)
            sigma = float(np.std(z - z.mean()))
            r = run_zc(t, z, 0.5, 120.0)
            if r:
                h13, nw, tm = r
                print(f"{hs:>5.1f} {nc:>4d} {h13:>7.3f} {h13/hs:>8.3f} "
                      f"{h13/(4*sigma):>8.3f} {nw:>5d}")

    print()
    print("=" * 92)
    print("因素 3：帧率（采样率 → Nyquist → 尖峰削平）")
    print("=" * 92)
    print(f"{'Hs':>5s} {'fs':>6s} {'h13':>7s} {'H13/Hs':>8s} {'H13/4σ':>8s} {'n波':>5s}")
    for hs in (0.5, 4.0):
        for fs in (2.8, 5.0, 10.0, 20.0):
            t, z, _ = eta_series(hs, 45.0, fs=fs)
            sigma = float(np.std(z - z.mean()))
            r = run_zc(t, z, 0.5, 120.0)
            if r:
                h13, nw, tm = r
                print(f"{hs:>5.1f} {fs:>6.1f} {h13:>7.3f} {h13/hs:>8.3f} "
                      f"{h13/(4*sigma):>8.3f} {nw:>5d}")

    print()
    print("=" * 92)
    print("因素 4：方向（0/45/90°，影响 2D 空间合成 → 单点 η(t) 的谱形）")
    print("=" * 92)
    print(f"{'Hs':>5s} {'dir':>5s} {'h13':>7s} {'H13/Hs':>8s} {'H13/4σ':>8s} {'n波':>5s}")
    for hs in (0.5, 4.0):
        for d in (5.0, 45.0, 90.0):
            t, z, _ = eta_series(hs, d)
            sigma = float(np.std(z - z.mean()))
            r = run_zc(t, z, 0.5, 120.0)
            if r:
                h13, nw, tm = r
                print(f"{hs:>5.1f} {d:>5.1f} {h13:>7.3f} {h13/hs:>8.3f} "
                      f"{h13/(4*sigma):>8.3f} {nw:>5d}")


if __name__ == "__main__":
    main()
