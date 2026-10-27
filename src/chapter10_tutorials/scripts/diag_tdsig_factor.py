#!/usr/bin/env python3
"""时域 SIG 的解析换算因子验证。

"本质解法"主张：把 SIG 从**单帧空间**搬到**时间序列**后，口径偏差可用
半正态分布的解析关系修正（而非经验系数）。本脚本验证该解析关系在生成端
条件下成立。

要点：
  E[top-1/3 of |N(0,σ²)|] = 1.4991 σ   （半正态 top-1/3 均值，解析）
  ⇒ A_sig_td / σ = 1.4991  ⇒ Hs = 4σ = 4·A_sig_td / 1.4991 = 2.6682·A_sig_td
  对照：旧空间口径 Hs = 2·A_sig 是**误用**（2×1.4991 = 2.998 ≠ 4），差 −25.0%。
"""
import math
import sys
import numpy as np

sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
from wave_irregular_publisher_portable import (  # noqa: E402
    ochi_hubble_bimodal_spectrum,
    _equal_energy_omegas,
)

HN = 1.4991          # E[top-1/3 |N(0,1)|]，解析值
RATE = 10.0


def gen_eta(hs, span=300.0, n_comp=10, seed=5, rate=RATE):
    """生成 η(t)（等能量离散 + 随机相位），与实验生成端一致。"""
    t1 = 5.1 * math.sqrt(hs)
    t2 = 2.0 * t1
    spec = lambda o: ochi_hubble_bimodal_spectrum(o, hs, t1, t2, 0.35, 1.5, 3.0)
    w1 = 2.0 * math.pi / t1
    w2 = 2.0 * math.pi / t2
    lo = 0.5 * min(w1, w2)
    hi = 3.0 * w1
    omegas, tv = _equal_energy_omegas(spec, lo, hi, n_comp)
    tv = float(tv)
    amp = math.sqrt(2.0 * tv * ((hs ** 2 / 16.0) / tv) / n_comp)
    n = int(span * rate)
    t = np.arange(n, dtype=float) / rate
    rng = np.random.default_rng(seed)
    phases = rng.uniform(0.0, 2.0 * math.pi, n_comp)
    eta = np.zeros(n, dtype=float)
    for i in range(n_comp):
        eta += amp * np.cos(float(omegas[i]) * t + float(phases[i]))
    return eta


def tail_amp(x, frac=1.0 / 3.0):
    """|x| 的 top-frac 均值。"""
    a = np.abs(x - float(np.mean(x)))
    k = max(1, int(math.ceil(a.size * frac)))
    return float(np.mean(np.sort(a)[::-1][:k]))


def main():
    print("=" * 88)
    print("时域 SIG 解析换算验证（生成端条件：Ochi 双峰 / N=10 等能量 / 300 s / 10 Hz）")
    print("=" * 88)
    print(f"{'Hs':>5s} {'4σ/Hs':>9s} {'A_tail/σ':>10s} {'2A/σ（旧SIG用）':>16s} "
          f"{'4A/HN/Hs（新）':>15s} {'峰度':>7s}")
    for hs in (0.5, 1.0, 2.0, 3.0, 4.0):
        r4, ra, rn, rk = [], [], [], []
        for sd in range(12):
            e = gen_eta(hs, seed=100 + sd)
            s = float(np.std(e))
            A = tail_amp(e)
            r4.append(4.0 * s / hs)
            ra.append(A / s)
            rn.append(4.0 * A / HN / hs)
            m = e - float(np.mean(e))
            rk.append(float(np.mean(m ** 4) / (float(np.mean(m ** 2)) ** 2)))
        print(f"{hs:>5.1f} {np.median(r4):>9.4f} {np.median(ra):>10.4f} "
              f"{2*np.median(ra):>16.4f} {np.median(rn):>15.4f} {np.median(rk):>7.2f}")
    print()
    print(f"解析参考: A_tail/σ = {HN:.4f}    2A/σ = {2*HN:.4f}（=0.7496·4σ ⇒ 固有 −25.0%）")
    print(f"          4A/(HN·Hs) = 1.0000（时域 SIG 应命中）    高斯峰度 = 3.00")
    print()
    print("=" * 88)
    print("结论")
    print("=" * 88)
    print("  1) 4σ/Hs ≈ 1.000 ⇒ 时域 4σ 无需任何系数（本质恒等式 Hs=4√m0）")
    print(f"  2) A_tail/σ ≈ {HN} ⇒ 半正态解析关系成立 ⇒ 时域 SIG 换算系数 4/{HN} = 2.6682")
    print("  3) 峰度 ≈ 3 ⇒ η 近高斯 ⇒ 解析因子成立的前提满足")
    print("  4) 旧空间口径 2·A_sig = 0.7496·4σ ⇒ −25% 是**口径定义错**，非经验偏差")


if __name__ == "__main__":
    main()
