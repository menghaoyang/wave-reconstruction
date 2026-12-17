#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R5.9：真值口径共享模块（纯函数，无 ROS 依赖）。

两类波高真值，语义不同，**不可混用**：
- `dense_area_h13`：5×5 网格的**空间中位序列**再做上跨零点 → H1/3。
  与 R5.7/R5.8 完全一致（历史可比），用于 ZC / SIG 这类 H1/3 型口径。
- `dense_area_sigma4`：5×5 网格**逐点** 4·std(z) 的面积平均 → Hm0 型真值。
  Hm0/4σ 是谱矩量，用"面积中位序列"会随方向展宽额外衰减（短峰更甚），
  逐点方差平均对谱型中立，用于 4σ / 集合谱 Hm0 / LSE Hm0。
"""
import math
import statistics

import numpy as np


def components_from_pairs(rows):
    """把 [(amplitude, wavelength, period, direction_deg, phase0), ...] 规整为 float 元组。"""
    out = []
    for row in rows:
        if len(row) < 5:
            continue
        amp, wavelength, period, direction, phase0 = (float(v) for v in row[:5])
        if wavelength <= 0.0 or period <= 0.0:
            continue
        out.append((amp, wavelength, period, direction, phase0))
    return out


def dense_surface(components, end_time, duration=300.0, dt=0.05,
                  x_min=-3.0, x_max=3.0, y_min=-3.0, y_max=3.0, grid_n=5):
    """在网格点上重建真实波面，返回 (surface[n_pts, n_t], x, y)。"""
    sample_count = int(round(duration / dt))
    relative_time = np.arange(sample_count, dtype=float) * dt
    start_time = float(end_time) - float(duration)
    axis_x = np.linspace(x_min, x_max, grid_n)
    axis_y = np.linspace(y_min, y_max, grid_n)
    xx, yy = np.meshgrid(axis_x, axis_y, indexing="xy")
    x = xx.ravel()
    y = yy.ravel()
    surface = np.zeros((x.size, sample_count), dtype=float)
    for amplitude, wavelength, period, direction, phase0 in components:
        k = 2.0 * math.pi / wavelength
        omega = 2.0 * math.pi / period
        theta = math.radians(direction)
        spatial = k * (math.cos(theta) * x + math.sin(theta) * y) + phase0
        time_phase = -omega * (start_time + relative_time)
        surface += amplitude * np.sin(spatial[:, None] + time_phase[None, :])
    return surface, x, y


def time_domain_h13(z, dt, min_period=2.5, max_period=25.0):
    """上跨零点 H1/3（沿用既有实现）。"""
    z = np.asarray(z, dtype=float)
    if z.size < 3:
        return None
    z = z - float(np.mean(z))
    crossings = np.flatnonzero((z[:-1] < 0.0) & (z[1:] >= 0.0))
    if crossings.size < 2:
        return None
    alpha = -z[crossings] / (z[crossings + 1] - z[crossings] + 1e-12)
    crossing_times = (crossings + alpha) * dt
    periods = np.diff(crossing_times)
    heights = []
    for i, period in enumerate(periods):
        if min_period <= period <= max_period:
            segment = z[crossings[i] + 1:crossings[i + 1] + 1]
            if segment.size:
                heights.append(float(np.max(segment) - np.min(segment)))
    if not heights:
        return None
    heights.sort(reverse=True)
    return statistics.mean(heights[:max(1, len(heights) // 3)])


def dense_area_h13(components, end_time, duration=300.0, dt=0.05,
                   x_min=-3.0, x_max=3.0, y_min=-3.0, y_max=3.0, grid_n=5,
                   min_period=2.5, max_period=25.0):
    """面积中位序列的 H1/3（历史口径，勿改）。"""
    surface, _, _ = dense_surface(components, end_time, duration=duration, dt=dt,
                                  x_min=x_min, x_max=x_max, y_min=y_min, y_max=y_max,
                                  grid_n=grid_n)
    return time_domain_h13(np.median(surface, axis=0), dt,
                           min_period=min_period, max_period=max_period)


def dense_probe_h13(components, end_time, duration=300.0, dt=0.05,
                    x_min=-3.0, x_max=3.0, y_min=-3.0, y_max=3.0, grid_n=5,
                    min_period=2.5, max_period=25.0):
    """逐空间位置求 H1/3 后取中位数，与 ZC 探针融合算子的顺序一致。

    ``H1/3(median_xy(eta))`` 与 ``median_xy(H1/3(eta))`` 不可交换；
    前者是 ``dense_area_h13`` 的面积合成序列口径，后者才是逐探针 ZC 的配对真值。
    """
    surface, _, _ = dense_surface(components, end_time, duration=duration, dt=dt,
                                  x_min=x_min, x_max=x_max, y_min=y_min, y_max=y_max,
                                  grid_n=grid_n)
    values = [time_domain_h13(row, dt, min_period=min_period, max_period=max_period)
              for row in surface]
    values = [float(value) for value in values
              if value is not None and math.isfinite(value)]
    return float(statistics.median(values)) if values else None


def dense_area_sigma4(components, end_time, duration=300.0, dt=0.05,
                      x_min=-3.0, x_max=3.0, y_min=-3.0, y_max=3.0, grid_n=5):
    """逐点 4·std 的面积平均（Hm0 型真值）。"""
    surface, _, _ = dense_surface(components, end_time, duration=duration, dt=dt,
                                  x_min=x_min, x_max=x_max, y_min=y_min, y_max=y_max,
                                  grid_n=grid_n)
    if surface.size == 0:
        return None
    sigma = surface.std(axis=1)
    return float(4.0 * np.mean(sigma))


def circular_diff(a_deg, b_deg, period=360.0):
    """圆周最短角差 a−b，结果落在 [−period/2, period/2)。"""
    if not (math.isfinite(a_deg) and math.isfinite(b_deg)):
        return float("nan")
    half = 0.5 * float(period)
    d = (float(a_deg) - float(b_deg)) % float(period)
    if d > half:
        d -= float(period)
    return d


def true_dual_peaks(hs, tp_ratio=2.0, tp_coeff=5.1):
    """生成器 tp_auto 语义：Tp1 = 5.1√Hs（风浪），Tp2 = tp_ratio·Tp1（涌浪）。"""
    tp1 = tp_coeff * math.sqrt(max(float(hs), 0.0))
    return tp1, tp_ratio * tp1


def regression_slope(xs, ys):
    """最小二乘斜率（用于 1/√N_w 标度检验等）。"""
    xs = np.asarray(xs, dtype=float)
    ys = np.asarray(ys, dtype=float)
    ok = np.isfinite(xs) & np.isfinite(ys)
    if ok.sum() < 3:
        return float("nan")
    xs, ys = xs[ok], ys[ok]
    xs = xs - xs.mean()
    den = float((xs * xs).sum())
    if den <= 0.0:
        return float("nan")
    return float((xs * (ys - ys.mean())).sum() / den)
