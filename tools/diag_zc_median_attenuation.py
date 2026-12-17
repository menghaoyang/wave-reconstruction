#!/usr/bin/env python3
"""验证 ZC 波高低估的根因：3 点滑动中值滤波的削峰衰减。

背景
----
`wave_reconstruction.py` 的 `zc_smooth_window` 默认 3（launch 也是 3），
`_compute_probe_metrics` 在计算零上跨与单波极差**之前**对探针序列做滑动中值滤波。
3 点中值取的是三点中的中位数，对等间隔采样的正弦而言恰好等于中心样本，
因此峰值被压到 cos(2π·Δt/T)，衰减只取决于 Δt/T 之比。

`_refine_extremum_values` 的三点抛物线只能补偿"离散取极值"的损失，
对已经被中值抹平（形成平顶）的序列无效。

本脚本用**纯数值实验**复现该管线，把解析预测与实测衰减对齐，
以便判断修复方案（关闭中值 / 降低抽稀）能达到什么精度。

用法
----
    python3 tools/diag_zc_median_attenuation.py
"""
import math
import sys

import numpy as np


def median3(z: np.ndarray) -> np.ndarray:
    """与生产代码一致的 3 点滑动中值（edge padding）。"""
    pad = 1
    zp = np.pad(np.asarray(z, dtype=float), (pad, pad), mode="edge")
    sw = np.lib.stride_tricks.as_strided(
        zp, shape=(z.size, 3), strides=(zp.strides[0],) * 2)
    return np.median(sw, axis=1)


def h13_by_zero_crossing(t: np.ndarray, z: np.ndarray) -> float:
    """按生产的零上跨分段取极差，返回 H1/3（最高三分之一波高的均值）。"""
    z = np.asarray(z, dtype=float)
    z = z - float(np.mean(z))
    dt = np.diff(t)
    up = (z[:-1] < 0.0) & (z[1:] >= 0.0) & (dt > 0.0)
    idx = np.flatnonzero(up)
    if idx.size < 3:
        return float("nan")
    heights = []
    for m in range(idx.size - 1):
        seg = z[idx[m] + 1:idx[m + 1] + 1]
        if seg.size >= 1:
            heights.append(float(seg.max() - seg.min()))
    if len(heights) < 3:
        return float("nan")
    h = np.sort(np.asarray(heights, dtype=float))[::-1]
    k = max(1, int(round(h.size / 3.0)))
    return float(np.mean(h[:k]))


def run_case(tp_sec: float, dt: float, span_sec: float, amplitude: float,
             use_median: bool, seed: int = 0) -> float:
    """生成单色波，跑管线，返回 H1/3 的相对误差（%）。"""
    rng = np.random.default_rng(seed)
    n = int(span_sec / dt)
    t = np.arange(n, dtype=float) * dt
    # 随机初相位，避免恰好踩在采样点上造成乐观/悲观偏置
    phase = float(rng.uniform(0.0, 2.0 * math.pi))
    z = amplitude * np.sin(2.0 * math.pi * t / tp_sec + phase)
    z_proc = median3(z) if use_median else z.copy()
    h_est = h13_by_zero_crossing(t, z_proc)
    # 真值：同一段连续信号的高 1/3 波高（用密集采样做参考）
    td = np.arange(int(span_sec / (dt / 40.0)), dtype=float) * (dt / 40.0)
    zd = amplitude * np.sin(2.0 * math.pi * td / tp_sec + phase)
    h_ref = h13_by_zero_crossing(td, zd)
    if not math.isfinite(h_est) or not math.isfinite(h_ref) or h_ref <= 0:
        return float("nan")
    return 100.0 * (h_est / h_ref - 1.0)


def main() -> int:
    dt = 0.706          # 实测：samples=425 / 300 s
    span = 300.0
    print("=== 3 点滑动中值的削峰衰减：解析式 vs 数值管线 ===")
    print(f"Δt = {dt:.3f} s, 窗长 = {span:.0f} s\n")
    print(f"{'T(s)':>7} {'Δt/T':>7} {'cos(2πΔt/T)-1':>15} "
          f"{'中值ON':>9} {'中值OFF':>9} {'Δt=0.25 中值ON':>15}")
    for tp in (6.5, 8.0, 12.0, 18.4, 22.7, 30.0):
        pred = (math.cos(2.0 * math.pi * dt / tp) - 1.0) * 100.0
        on = np.nanmedian([run_case(tp, dt, span, 1.0, True, s) for s in range(5)])
        off = np.nanmedian([run_case(tp, dt, span, 1.0, False, s) for s in range(5)])
        dt2 = 0.25
        pred2 = (math.cos(2.0 * math.pi * dt2 / tp) - 1.0) * 100.0
        on2 = np.nanmedian([run_case(tp, dt2, span, 1.0, True, s) for s in range(5)])
        print(f"{tp:7.1f} {dt/tp:7.3f} {pred:15.2f} {on:9.2f} {off:9.2f} "
              f"{on2:9.2f} (解析 {pred2:.2f})")
    print("\n结论：")
    print("  · Δt/T 越大，中值削峰越重；h05L(Δt/T≈0.109) 一档即达 −20% 量级。")
    print("  · 关闭中值（中值OFF）后只剩离散取极值损失，量级 −3~−5%。")
    print("  · 把抽稀降到 Δt=0.25 s 可让中值ON 也回到个位数百分比。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
