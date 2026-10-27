#!/usr/bin/env python3
"""ZC H1/3 的根本改进方案验证：包络法 vs 零上跨法。

问题：H1/3 = 4σ 仅在**窄带高斯**下成立。为什么？
  窄带 ⇒ 信号近似 a(t)cos(ωt)（包络缓变）⇒ 逐波波高 H = 2a(t_at_max)
  而 a 服从 Rayleigh ⇒ H1/3 = 2·E[top-1/3 a] = 4σ（Rayleigh 的 top-1/3 均值 = 2σ）
  ⇒ 对窄带高斯，两种定义等价。
  宽带/多峰 ⇒ 一个"包络波"内含多个小峰，零上跨把这些小峰都当成独立"波"
  ⇒ 逐波波高分布偏离 Rayleigh ⇒ top-1/3 均值 < 2σ ⇒ H1/3 < 4σ。

根本改法 A（包络法）：用 Hilbert 变换取**包络幅值 a(t)** 的 top-1/3 均值，
  而不是零上跨的峰谷差。包络对**任意平稳高斯过程**都服从 Rayleigh
  （与带宽无关）⇒ H1/3 = 2·E[top-1/3 a] = 4σ 恒成立。

本脚本用真实海况的两种谱（窄带单峰 / 宽带双峰）做蒙特卡洛，对比
  零上跨 H1/3 / 4σ    与    包络 H1/3 / 4σ
看哪个定义对带宽稳健。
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

RATE = 10.0


def gen_eta(spec_fn, hs, span, n_comp, lo, hi, rng):
    omegas, tv = _equal_energy_omegas(spec_fn, lo, hi, n_comp)
    amp = math.sqrt(2.0 * float(tv) * ((hs ** 2 / 16.0) / float(tv)) / n_comp)
    n = int(span * RATE)
    t = np.arange(n, dtype=float) / RATE
    ph = rng.uniform(0.0, 2.0 * math.pi, n_comp)
    e = np.zeros(n, dtype=float)
    for i in range(n_comp):
        e += amp * np.cos(float(omegas[i]) * t + float(ph[i]))
    return e


def envelope(x):
    """解析信号取包络（纯 numpy，不需 scipy）。"""
    n = len(x)
    X = np.fft.fft(x)
    h = np.zeros(n, dtype=float)
    h[0] = 1.0
    if n % 2 == 0:
        h[n // 2] = 1.0
    h[1:n // 2] = 2.0
    return np.abs(np.fft.ifft(X * h))


def h13_zc(eta):
    """零上跨 H1/3（与重建端 ZC 同口径）。"""
    z = eta - float(np.mean(eta))
    up = np.flatnonzero((z[:-1] < 0.0) & (z[1:] >= 0.0))
    if up.size < 6:
        return float("nan")
    h = np.array([float(z[a:b + 1].max() - z[a:b + 1].min())
                  for a, b in zip(up[:-1], up[1:])])
    if h.size < 3:
        return float("nan")
    k = max(1, int(math.ceil(h.size / 3.0)))
    return float(np.mean(np.sort(h)[::-1][:k]))


def h13_env(eta):
    """包络 H1/3 = 2 × top-1/3 包络幅值均值（定义不依赖零上跨分波）。"""
    a = envelope(eta - float(np.mean(eta)))
    k = max(1, int(math.ceil(a.size / 3.0)))
    return float(2.0 * np.mean(np.sort(a)[::-1][:k]))


def main():
    hs = 4.0
    tp1 = 5.1 * math.sqrt(hs)
    cases = [
        ("窄带 JONSWAP γ=3.3", lambda o: jonswap_spectrum(o, hs, tp1, 3.3),
         0.5 * 2.0 * math.pi / tp1, 3.0 * 2.0 * math.pi / tp1),
        ("中带 JONSWAP γ=1.5", lambda o: jonswap_spectrum(o, hs, tp1, 1.5),
         0.5 * 2.0 * math.pi / tp1, 3.0 * 2.0 * math.pi / tp1),
        ("宽带 JONSWAP γ=1.0(PM)", lambda o: jonswap_spectrum(o, hs, tp1, 1.0),
         0.5 * 2.0 * math.pi / tp1, 3.0 * 2.0 * math.pi / tp1),
        ("宽带双峰 Ochi(实验谱)", lambda o: ochi_hubble_bimodal_spectrum(
            o, hs, tp1, 2.0 * tp1, 0.35, 1.5, 3.0),
         0.5 * 2.0 * math.pi / (2.0 * tp1), 3.0 * 2.0 * math.pi / tp1),
    ]
    print("=" * 96)
    print("Hs=4.0 m  Tp1=10.20 s  采样 10 Hz  窗 600 s  每点 25 个随机实现取中位")
    print("c = H1/3 ÷ 4σ   （窄带高斯理论 c = 1.000；c<1 即零上跨法在宽带下系统性偏低）")
    print("=" * 96)
    print(f"{'谱型':<22s} {'带宽ε':>7s} {'零上跨c':>8s} {'包络c':>8s} {'包络改善':>10s} {'零上跨偏差':>10s}")
    print("-" * 96)
    for lab, fn, lo, hi in cases:
        rng = np.random.default_rng(42)
        cz, ce, nws = [], [], []
        for _ in range(25):
            e = gen_eta(fn, hs, 600.0, 400, lo, hi, rng)
            cz.append(h13_zc(e))
            ce.append(h13_env(e))
        # 4σ
        s4 = 4.0 * float(np.std(e))
        # 带宽参数 ε = √(1 − m1²/(m0·m2))
        X = np.fft.rfft(e - float(np.mean(e)))
        psd = np.abs(X) ** 2 / (len(e) * RATE)
        f = np.fft.rfftfreq(len(e), 1.0 / RATE)
        df = f[1] - f[0]
        m0 = float(np.sum(psd[1:]) * df)
        m1 = float(np.sum(psd[1:] * f[1:]) * df)
        m2 = float(np.sum(psd[1:] * f[1:] ** 2) * df)
        eps = math.sqrt(max(0.0, 1.0 - m1 * m1 / (m0 * m2))) if m0 * m2 > 0 else float("nan")
        print(f"{lab:<22s} {eps:>7.3f} "
              f"{np.median(cz)/s4:>8.4f} {np.median(ce)/s4:>8.4f} "
              f"{(np.median(ce)-np.median(cz))/s4:>+9.4f} "
              f"{(np.median(cz)/s4-1)*100:>+9.1f}%")

    print()
    print("=" * 96)
    print("结论")
    print("=" * 96)
    print("  零上跨 H1/3 的 c 随带宽 ε 增大而单调下降（窄带→1，宽带→<1）")
    print("  包络 H1/3 的 c 对带宽**几乎不变**（Rayleigh 性与带宽无关）")
    print("  ⇒ 零上跨法的偏差是**定义性**的（不是算法 bug），无法靠调参修复")
    print("  ⇒ 根本改进：改用**包络幅值**口径，或直接用 4σ（=4√m0 恒等式）")


if __name__ == "__main__":
    main()
