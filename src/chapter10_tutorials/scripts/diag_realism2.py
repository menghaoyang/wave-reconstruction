#!/usr/bin/env python3
"""真实海况可迁移性：两个剩余疑点

疑点 1：R2.6 的 c_int 表格随 Hs 变化（0.826@0.5 → 0.941@4.0）。
        但谱是自相似的（频带按 ωp 同比缩放）⇒ 物理上 c_int 不应随 Hs 变。
        离线复现验证：该 Hs 依赖是真效应，还是重建链路（探针聚合）造成的？

疑点 2：k_ap 公式假设**长峰波（单向）**。真实海况是短峰波（方向扩散 20~40°）。
        方向扩散对 k_ap 的影响有多大？（含则有方向谱，工程上常用的简化是单向）
"""
import math
import sys
import numpy as np

sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
from wave_irregular_publisher_portable import (  # noqa: E402
    ochi_hubble_bimodal_spectrum,
)
from wave_irregular_publisher_portable import _equal_energy_omegas  # noqa: E402

G = 9.81
RATE = 10.0


def make_eta(spec_fn, hs, span_sec, n_comp, rng, lo, hi):
    omegas, tv = _equal_energy_omegas(spec_fn, lo, hi, n_comp)
    sc = (hs ** 2 / 16.0) / tv if tv > 0 else 1.0
    amp = math.sqrt(2.0 * tv * sc / n_comp)
    n = int(span_sec * RATE)
    t = np.arange(n, dtype=float) / RATE
    ph = rng.uniform(0.0, 2.0 * math.pi, n_comp)
    e = np.zeros(n, dtype=float)
    for i in range(n_comp):
        e += amp * np.cos(float(omegas[i]) * t + float(ph[i]))
    return e


def h13(eta):
    z = eta - float(np.mean(eta))
    up = np.flatnonzero((z[:-1] < 0.0) & (z[1:] >= 0.0))
    if up.size < 6:
        return float("nan")
    h = [float(z[a:b + 1].max() - z[a:b + 1].min()) for a, b in zip(up[:-1], up[1:])]
    h = np.array(h)
    if h.size < 3:
        return float("nan")
    k = max(1, int(math.ceil(h.size / 3.0)))
    return float(np.mean(np.sort(h)[::-1][:k]))


def c_int(spec_fn, hs, span, n, lo, hi, n_real=30, seed=11):
    rng = np.random.default_rng(seed)
    r = []
    for _ in range(n_real):
        e = make_eta(spec_fn, hs, span, n, rng, lo, hi)
        h = h13(e)
        s4 = 4.0 * float(np.std(e))
        if np.isfinite(h) and s4 > 0:
            r.append(h / s4)
    return float(np.median(r)) if r else float("nan")


def sinc(x):
    return 1.0 if abs(x) < 1e-12 else math.sin(x) / x


def k_ap_dir(freqs, S, Lx, Ly, spread_deg, n_th=181, fmin=0.01, fmax=2.0):
    """含方向扩散的 k_ap：对方向做高斯加权积分（spread=0 退化为单向）。"""
    m = (freqs >= fmin) & (freqs <= fmax) & (S > 0.0)
    f = freqs[m]
    s = S[m]
    if f.size == 0:
        return float("nan")
    df = float(f[1] - f[0]) if f.size > 1 else 1.0
    e = s * df
    lam = G / (2.0 * math.pi * f ** 2)
    if spread_deg <= 0.0:
        th = math.radians(45.0)
        a = np.pi * Lx * math.cos(th) / lam
        b = np.pi * Ly * math.sin(th) / lam
        sup = 1.0 - np.array([sinc(v) for v in a]) ** 2 * np.array([sinc(v) for v in b]) ** 2
        return math.sqrt(max(float((e * sup).sum() / e.sum()), 1e-9))
    # 高斯方向分布（截断 ±3σ）
    sig = math.radians(spread_deg)
    ths = np.linspace(-3.0 * sig, 3.0 * sig, n_th)
    w = np.exp(-0.5 * (ths / sig) ** 2)
    w /= w.sum()
    acc = 0.0
    for th, wt in zip(ths, w):
        t = math.radians(45.0) + float(th)
        a = np.pi * Lx * math.cos(t) / lam
        b = np.pi * Ly * math.sin(t) / lam
        sup = 1.0 - np.array([sinc(v) for v in a]) ** 2 * np.array([sinc(v) for v in b]) ** 2
        acc += wt * float((e * sup).sum() / e.sum())
    return math.sqrt(max(acc, 1e-9))


def main():
    hs = 4.0
    tp1 = 5.1 * math.sqrt(hs)
    tp2 = 2.0 * tp1
    print("=" * 80)
    print("疑点 1：c_int 的 Hs 依赖是真效应还是链路产物？")
    print("（谱自相似 ⇒ 物理上 c_int 应与 Hs 无关；离线生成不含探针/聚合环节）")
    print("=" * 80)
    print(f"{'Hs':>5s} {'Tp1':>6s} {'300s内波数':>10s} {'离线 c_int':>11s} {'R2.6 表格值':>12s} {'差':>8s}")
    table = {0.5: 0.826, 1.0: 0.859, 2.0: 0.909, 3.0: 0.919, 4.0: 0.941}
    for h in (0.5, 1.0, 2.0, 3.0, 4.0):
        t1 = 5.1 * math.sqrt(h)
        t2 = 2.0 * t1
        fn = lambda o, t1=t1, t2=t2, h=h: ochi_hubble_bimodal_spectrum(o, h, t1, t2, 0.35, 1.5, 3.0)
        w1 = 2.0 * math.pi / t1
        w2 = 2.0 * math.pi / t2
        lo = 0.5 * min(w1, w2)
        hi = 3.0 * w1
        c = c_int(fn, h, 300.0, 10, lo, hi)
        nw = 300.0 / t1
        print(f"{h:>5.1f} {t1:>6.2f} {nw:>10.0f} {c:>11.4f} {table[h]:>12.4f} {(c/table[h]-1)*100:>+7.1f}%")

    print()
    print("=" * 80)
    print("疑点 2：k_ap 对【方向扩散】的敏感性（真实海况为短峰波）")
    print("=" * 80)
    # 用实验的实际谱（Ochi 双峰，Hs=4）计算
    hh = 4.0
    t1 = 5.1 * math.sqrt(hh)
    fn = lambda o: ochi_hubble_bimodal_spectrum(o, hh, t1, 2.0 * t1, 0.35, 1.5, 3.0)
    w1 = 2.0 * math.pi / t1
    om = np.linspace(0.5 * 0.5 * w1, 3.0 * w1, 4000)
    fr = om / (2.0 * math.pi)
    Sf = np.array([fn(o) / (2.0 * math.pi) for o in om])
    print("  L=20 m 域（标称孔径 Lx=19, Ly=20）")
    print(f"  {'扩散角':>8s} {'k_ap':>8s} {'相对单向':>10s}")
    base = None
    for sp in (0.0, 10.0, 20.0, 30.0, 40.0):
        k = k_ap_dir(fr, Sf, 19.0, 20.0, sp)
        if base is None:
            base = k
        lab = "单向(长峰)" if sp == 0.0 else f"±{sp:.0f}°"
        print(f"  {lab:>8s} {k:>8.4f} {(k/base-1)*100:>+9.1f}%")
    print("  L=12 m 域（标称孔径 Lx=11, Ly=12）")
    print(f"  {'扩散角':>8s} {'k_ap':>8s} {'相对单向':>10s}")
    base = None
    for sp in (0.0, 10.0, 20.0, 30.0, 40.0):
        k = k_ap_dir(fr, Sf, 11.0, 12.0, sp)
        if base is None:
            base = k
        lab = "单向(长峰)" if sp == 0.0 else f"±{sp:.0f}°"
        print(f"  {lab:>8s} {k:>8.4f} {(k/base-1)*100:>+9.1f}%")


if __name__ == "__main__":
    main()
