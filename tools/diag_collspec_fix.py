#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""集合谱 Hm0 偏低：修复前后的定量验收（2026-11-01）

调用**真实模块** `wave_reconstruction_method_probe_grid._probe_spectrum`，在合成波场
上对比三组设置：
  A 旧口径：level_mode=spectral, window=hann,  n_tapers=1   （= R3.7/R3.8 线上行为）
  B 换窗/多锥度：level_mode=spectral, window=tukey, n_tapers=4
  C 新口径：level_mode=variance, window=tukey, n_tapers=4   （本次修复默认）

并校验：
  * Parseval 一致性：∫S df 应等于 m0（保形标定后）
  * 形状不变：三种设置的 Tp 应一致（谱形状不因能量标定而改变）
  * n_used 语义：应为"参与平均的周期图个数"而非 1

用法：python3 -u tools/diag_collspec_fix.py [seeds]
"""
import math
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _HERE)
sys.path.insert(0, os.path.join(_HERE, "..", "src", "chapter10_tutorials", "src"))

from diag_collspec_rootcause2 import ochi_two_peak, make_series  # noqa: E402

import wave_reconstruction_method_probe_grid as PG  # noqa: E402


def run(seeds=120, dur=300.0, fs=4.0, n_probe=1):
    cases = (
        ("A 旧(spectral,hann,K1)", dict(level_mode="spectral", window="hann", n_tapers=1)),
        ("B 仅换窗(spectral,tukey,K4)", dict(level_mode="spectral", window="tukey", n_tapers=4)),
        ("C 新默认(variance,hann,K1)", dict(level_mode="variance", window="hann", n_tapers=1)),
    )
    print(f"\n{'=' * 92}")
    print(f"记录长度 {dur:.0f} s / 采样 {fs:.0f} Hz / 探针数 {n_probe} / 种子 {seeds}")
    print(f"{'设置':<28}{'Hs=4 mean%':>12}{'std%':>8}{'Hs=1 mean%':>13}{'std%':>8}"
          f"{'n_used':>8}{'Parseval':>10}")
    print("-" * 92)
    for name, kw in cases:
        rows = {4.0: [], 1.0: []}
        n_u, pars = [], []
        for sd in range(seeds):
            for hs, tp1 in ((4.0, 10.2), (1.0, 5.1)):
                w = ochi_two_peak(hs, tp1, seed=sd)
                series = []
                for _ in range(n_probe):
                    series += make_series(w, fs, dur, mode="single", seed=sd + len(series))
                r = PG._probe_spectrum(series, 3.0, 25.0, **kw)
                if r is None:
                    continue
                hm0, tp, n_used, freqs, S = r
                rows[hs].append(100.0 * (hm0 - hs) / hs)
                n_u.append(n_used)
                # Parseval：∫S df 与 4√(∫S df) 的自洽性
                df = float(freqs[1] - freqs[0])
                m0 = float(np.sum(S) * df)
                pars.append(100.0 * (4.0 * math.sqrt(m0) - hm0) / hm0)
        a = np.array(rows[4.0])
        b = np.array(rows[1.0])
        print(f"{name:<28}{a.mean():>+12.2f}{a.std():>8.2f}{b.mean():>+13.2f}{b.std():>8.2f}"
              f"{np.mean(n_u):>8.1f}{np.mean(pars):>9.2f}%")


def tp_shape_check(seed=7):
    """形状不变性：同一序列，三种设置下的 Tp 应一致。"""
    w = ochi_two_peak(4.0, 10.2, seed=seed)
    s = make_series(w, 4.0, 300.0, mode="single", seed=seed)
    print("\n形状不变性（同一序列：Hm0 应被修正，Tp 应完全不变）")
    for name, kw in (
        ("旧 spectral", dict(level_mode="spectral", window="hann", n_tapers=1)),
        ("新 variance", dict(level_mode="variance", window="hann", n_tapers=1)),
    ):
        hm0, tp, n_used, freqs, S = PG._probe_spectrum(s, 3.0, 25.0, **kw)
        df = float(freqs[1] - freqs[0])
        pk = freqs[int(np.argmax(S[(freqs >= 1 / 25.0) & (freqs <= 1 / 3.0)]))]
        print(f"  {name:<20} Hm0={hm0:6.3f} m  Tp={tp:6.2f} s  谱峰={1.0 / pk:6.2f} s  "
              f"n_used={n_used:3d}  ΣS·df={np.sum(S) * df:8.4f}")


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 120
    run(seeds=n, dur=300.0, n_probe=1)
    run(seeds=n, dur=300.0, n_probe=4)
    run(seeds=n, dur=900.0, n_probe=1)
    tp_shape_check()
