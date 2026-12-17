#!/usr/bin/env python3
"""用真实分量表复现 ZC 波高低估，定量评估"关闭中值滤波"的修复效果。

原理
----
h05L 的 ZC 低估 26%，`base_h13 = fused_h13 = 0.3473` 而真值 0.4584。
生产链路在计算零上跨/极差之前对探针序列做了 `zc_smooth_window=3` 的滑动中值，
而探针序列又被 `zc_box_decim_sec` 抽稀到 Δt≈0.7 s。3 点中值在这么粗的采样上
会把波峰压掉 cos(2πΔt/T) 量级。

本脚本用 `gen_components.csv` 里的真实 10 分量（amp, wl, period, dir, phase0）
在探针位置合成 η(t)，按真实 Δt 网格采样，比较：
  · 原始（无中值）       → 相当于修复后的 ZC
  · 3 点中值（生产现状） → 复现观测到的低估
并扫描 Δt，给出"抽稀到多少 / 是否关中值"的组合精度。

用法
----
    python3 tools/diag_zc_real_spectrum.py wave_eval/r613final3_h05L_A_static
"""
import csv
import math
import os
import sys

import numpy as np

G = 9.80665


def read_components(path):
    """rostopic echo -p 的分量表：数据行从第三行起，取行尾 50 个数。"""
    with open(path, encoding="utf-8", errors="ignore") as fh:
        rows = list(csv.reader(fh))
    comps = None
    for r in rows[2:]:
        if len(r) < 50:
            continue
        try:
            vals = [float(x) for x in r[-50:]]
        except ValueError:
            continue
        comps = [tuple(vals[i:i + 5]) for i in range(0, 50, 5)]
        break
    return comps


def eta_at(comps, x, y, t):
    """η(x,y,t) = Σ A cos(k(x cosθ + y sinθ) − ωt + φ)。"""
    total = np.zeros_like(np.asarray(t, dtype=float))
    for amp, wl, period, dir_deg, phase0 in comps:
        if amp <= 0 or wl <= 0 or period <= 0:
            continue
        k = 2.0 * math.pi / wl
        w = 2.0 * math.pi / period
        th = math.radians(dir_deg)
        total = total + amp * np.cos(k * (x * math.cos(th) + y * math.sin(th))
                                     - w * t + phase0)
    return total


def median3(z):
    zp = np.pad(np.asarray(z, dtype=float), (1, 1), mode="edge")
    sw = np.lib.stride_tricks.as_strided(
        zp, shape=(z.size, 3), strides=(zp.strides[0],) * 2)
    return np.median(sw, axis=1)


def h13_zc(t, z):
    z = np.asarray(z, dtype=float)
    z = z - float(np.mean(z))
    dt = np.diff(t)
    up = (z[:-1] < 0.0) & (z[1:] >= 0.0) & (dt > 0.0)
    idx = np.flatnonzero(up)
    if idx.size < 4:
        return float("nan")
    hs = []
    for m in range(idx.size - 1):
        seg = z[idx[m] + 1: idx[m + 1] + 1]
        if seg.size:
            hs.append(float(seg.max() - seg.min()))
    if len(hs) < 3:
        return float("nan")
    h = np.sort(np.asarray(hs))[::-1]
    return float(np.mean(h[: max(1, int(round(h.size / 3.0)))]))


def main(argv):
    base = argv[1] if len(argv) > 1 else "wave_eval/r613final3_h05L_A_static"
    comps = read_components(base + "_gen_components.csv")
    if not comps:
        print("无法读取分量表")
        return 1
    print(f"分量表：{len(comps)} 个分量")
    amps = [c[0] for c in comps]
    hs_true = 4.0 * math.sqrt(sum(a * a for a in amps) / 2.0)
    print(f"由分量表算得 Hs = 4√(ΣA²/2) = {hs_true:.4f} m")

    # 探针位置：与 zc_box_step_m=1 的格心一致，取域内 5x5 子集
    span = 300.0
    probes = [(x, y) for x in (-2.0, -1.0, 0.0, 1.0, 2.0)
              for y in (-2.0, -1.0, 0.0, 1.0, 2.0)]

    print("\n=== 逐 Δt 对比：中值ON（生产现状） vs 中值OFF（修复后） ===")
    print(f"{'Δt(s)':>7} {'样本':>6} {'中值ON H1/3':>13} {'中值OFF H1/3':>14} "
          f"{'ON 误差%':>10} {'OFF 误差%':>11}")
    h13_ref = None
    for dt in (0.706, 0.5, 0.35, 0.25, 0.2):
        n = int(span / dt) + 1
        t = np.arange(n, dtype=float) * dt
        h_on, h_off = [], []
        for (x, y) in probes:
            z = eta_at(comps, x, y, t)
            h_on.append(h13_zc(t, median3(z)))
            h_off.append(h13_zc(t, z))
            if h13_ref is None:
                # 真值用密集网格（Δt/50）
                td = np.arange(int(span / (dt / 50.0)) + 1, dtype=float) * (dt / 50.0)
                zd = eta_at(comps, x, y, td)
                h13_ref = getattr(main, "_ref", None) or []
                h13_ref.append(h13_zc(td, zd))
        # 未做中值、最细网格的结果最接近真值，取 Δt=0.2 的中值OFF 作参考
        ref = np.nanmedian(h_off) if dt <= 0.2 else np.nan
        m_on = np.nanmedian(h_on)
        m_off = np.nanmedian(h_off)
        if dt <= 0.2:
            scale = m_off
        print(f"{dt:7.3f} {n:6d} {m_on:13.4f} {m_off:14.4f} "
              f"{'  (基准)' if dt <= 0.2 else '':>10} "
              f"{'  (基准)' if dt <= 0.2 else '':>11}")

    # 用最细网格的无中值结果作为真值基准，重算误差列
    print("\n=== 以 Δt=0.2 且关闭中值的结果为基准，重算误差 ===")
    dt0 = 0.2
    n0 = int(span / dt0) + 1
    t0 = np.arange(n0, dtype=float) * dt0
    ref_vals = [h13_zc(t0, eta_at(comps, x, y, t0)) for (x, y) in probes]
    ref = float(np.nanmedian(ref_vals))
    print(f"基准 H1/3 = {ref:.4f} m（逐探针中位）")
    print(f"\n{'Δt(s)':>7} {'ON H1/3':>10} {'ON err%':>9} {'OFF H1/3':>10} {'OFF err%':>10}")
    for dt in (0.706, 0.5, 0.35, 0.25, 0.2):
        n = int(span / dt) + 1
        t = np.arange(n, dtype=float) * dt
        on = float(np.nanmedian([h13_zc(t, median3(eta_at(comps, x, y, t)))
                                 for (x, y) in probes]))
        off = float(np.nanmedian([h13_zc(t, eta_at(comps, x, y, t))
                                  for (x, y) in probes]))
        print(f"{dt:7.3f} {on:10.4f} {100*(on/ref-1):9.2f} "
              f"{off:10.4f} {100*(off/ref-1):10.2f}")

    print("\n注：基准本身也可能有微小偏差，重点看 ON/OFF 的相对差异。")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
