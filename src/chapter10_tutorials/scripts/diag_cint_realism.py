#!/usr/bin/env python3
"""真实性检验：H1/3 ÷ 4σ（zc_intrinsic_factor 的 c_int）在真实海况下能否成立？

第 2.6/2.7 轮的 c_int ≈ 0.83~0.94 是在**生成端条件**下测得的：
  10 条等能量谱线、300 s 窗、双峰 Ochi 谱。
本脚本用离线蒙特卡洛回答：这个系数是
  (A) 离散化产物（随 N 变 ⇒ 真实连续谱下消失，不可迁移）
  (B) 小样本偏差（随窗长变 ⇒ 真实系统用长窗才消失）
  (C) 物理带宽效应（随谱宽变、与 N/窗长无关 ⇒ 可迁移）

方法：由给定谱生成 η(t)，用与 ZC 算法一致的零上跨波法统计 H1/3，
      除以同序列 4σ，对多个随机相位实现取中位。
"""
import math
import sys
import numpy as np

sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
from wave_irregular_publisher_portable import (  # noqa: E402
    ochi_hubble_bimodal_spectrum,
    jonswap_spectrum,
    _equal_energy_omegas,
)

G = 9.81
RATE = 10.0          # 与实验一致（10 Hz）


def make_eta(spec_fn, hs, span_sec, n_comp, rng, omega_lo, omega_hi):
    """由谱生成 η(t)（等能量离散，与生成端一致）。"""
    omegas, total_var = _equal_energy_omegas(spec_fn, omega_lo, omega_hi, n_comp)
    scale = (hs ** 2 / 16.0) / total_var if total_var > 0 else 1.0
    amp = math.sqrt(2.0 * total_var * scale / n_comp)
    n = int(span_sec * RATE)
    t = np.arange(n, dtype=float) / RATE
    phases = rng.uniform(0.0, 2.0 * math.pi, n_comp)
    eta = np.zeros(n, dtype=float)
    for i in range(n_comp):
        eta += amp * np.cos(float(omegas[i]) * t + float(phases[i]))
    return eta


def h13_zero_upcross(eta, rate=RATE):
    """零上跨波法 H1/3 = top-1/3 的 (峰-谷) 均值（与 ZC 算法同口径）。"""
    z = eta - float(np.mean(eta))
    up = np.flatnonzero((z[:-1] < 0.0) & (z[1:] >= 0.0))
    if up.size < 6:
        return float("nan"), 0
    hs_list = []
    for a, b in zip(up[:-1], up[1:]):
        seg = z[a:b + 1]
        hs_list.append(float(seg.max() - seg.min()))
    h = np.array(hs_list)
    if h.size < 3:
        return float("nan"), h.size
    k = max(1, int(math.ceil(h.size / 3.0)))
    return float(np.mean(np.sort(h)[::-1][:k])), h.size


def measure(spec_fn, hs, span_sec, n_comp, omega_lo, omega_hi, n_real=40, seed=7):
    """多次实现取中位，返回 (c_int 中位, 4σ 中位, 波数中位)。"""
    rng = np.random.default_rng(seed)
    ratio = []
    nwav = []
    for _ in range(n_real):
        eta = make_eta(spec_fn, hs, span_sec, n_comp, rng, omega_lo, omega_hi)
        h13, nw = h13_zero_upcross(eta)
        s4 = 4.0 * float(np.std(eta))
        if np.isfinite(h13) and s4 > 0.0 and nw >= 6:
            ratio.append(h13 / s4)
            nwav.append(nw)
    if not ratio:
        return float("nan"), float("nan"), 0
    return float(np.median(ratio)), float(np.median(nwav)), len(ratio)


def main():
    hs = 4.0
    tp1 = 5.1 * math.sqrt(hs)
    tp2 = 2.0 * tp1
    # 双峰 Ochi（与实验一致）
    spec_bimodal = lambda o: ochi_hubble_bimodal_spectrum(o, hs, tp1, tp2, 0.35, 1.5, 3.0)
    wp1 = 2.0 * math.pi / tp1
    wp2 = 2.0 * math.pi / tp2
    lo = 0.5 * min(wp1, wp2)
    hi = 3.0 * wp1
    # 单峰 JONSWAP（更接近真实风浪，带宽更窄）
    spec_jswap = lambda o: jonswap_spectrum(o, hs, tp1, 3.3)
    lo_j, hi_j = 0.5 * wp1, 3.0 * wp1

    print("=" * 84)
    print("检验 A：c_int 是否随【分量数 N】变？（若变 ⇒ 离散化产物，不可迁移）")
    print("=" * 84)
    print(f"{'N':>7s} {'窗长':>7s} {'波数':>6s} {'c_int':>8s} {'相对 N=10 变化':>16s}")
    base = None
    for n in (10, 30, 100, 400, 2000, 8000):
        c, nw, nr = measure(spec_bimodal, hs, 300.0, n, lo, hi)
        if base is None:
            base = c
        print(f"{n:>7d} {300.0:>7.0f} {nw:>6.0f} {c:>8.4f} {(c/base-1)*100:>+15.2f}%")

    print()
    print("=" * 84)
    print("检验 B：c_int 是否随【窗长】变？（若变 ⇒ 小样本偏差，长窗下消失）")
    print("=" * 84)
    print(f"{'N':>7s} {'窗长':>7s} {'波数':>6s} {'c_int':>8s} {'相对 300s 变化':>16s}")
    for n in (10, 400):
        b = None
        for span in (300.0, 900.0, 1800.0, 3600.0):
            c, nw, nr = measure(spec_bimodal, hs, span, n, lo, hi, n_real=25)
            if b is None:
                b = c
            print(f"{n:>7d} {span:>7.0f} {nw:>6.0f} {c:>8.4f} {(c/b-1)*100:>+15.2f}%")
        print()

    print("=" * 84)
    print("检验 C：c_int 是否随【谱带宽】变？（若是 ⇒ 物理效应，可迁移）")
    print("=" * 84)
    print(f"{'谱型':<18s} {'N':>6s} {'窗长':>7s} {'c_int':>8s} {'波数':>6s}")
    for lab, fn, l, h in (("Ochi双峰(实验)", spec_bimodal, lo, hi),
                          ("JONSWAP单峰γ=3.3", spec_jswap, lo_j, hi_j)):
        for n, span in ((400, 3600.0),):
            c, nw, nr = measure(fn, hs, span, n, l, h, n_real=25)
            print(f"{lab:<18s} {n:>6d} {span:>7.0f} {c:>8.4f} {nw:>6.0f}")

    print()
    print("=" * 84)
    print("参照：窄带极限（单色波+微扰）应给出 c_int → 1.00")
    print("=" * 84)
    # 极窄带：仅 3 个极靠近的频率 ⇒ 近似单色
    def spec_narrow(o):
        return 1.0 if abs(o - wp1) < 0.02 * wp1 else 0.0
    c, nw, nr = measure(spec_narrow, hs, 3600.0, 3, 0.94 * wp1, 1.06 * wp1, n_real=15)
    print(f"  极窄带 N=3 窗=3600s: c_int={c:.4f}  波数={nw:.0f}")


if __name__ == "__main__":
    main()
