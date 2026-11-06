#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R5.10：方向能量分布估计（短峰主浪向）。

背景
----
R5.9 实测：短峰（方向展宽 σ=32.5°）下，现有"单方向 LSE"的主浪向误差达 13–22°。
离线判定实验（spec §2）证明根因是**模型失配**：短峰场由每频率 3 个同频相干子波
构成，干涉形成冻结斑纹，任何单方向模型只能给出折中方向；加长窗、扩大孔径均无效。

本模块改用**方向能量分布**：
1. 在每个频率上，对一批候选方向各建一对基函数（cos/sin 平面波），线性最小二乘；
2. 每个方向的能量 e(θ)=½(a²+b²)，跨频率累加得 E(θ)；
3. 主浪向 = E(θ) 的**圆周加权均值**（不是峰值方向——峰值会落在某个子波上）。

离线（h40，2 相位种子）：短峰 |Δθ| 从 12.3–30.6° 降到 3.6–7.1°；长峰从 0.02° 变为 3.0–3.4°。

不依赖 ROS，可离线单测。
"""
import math

import numpy as np

G = 9.81


def _decimate_frames(samples, decim_hz):
    """按帧抽稀：每个 1/decim_hz 秒时间槽只保留第一帧。

    注意：同一帧的多行共享同一时间戳，因此必须按**时间戳集合**筛选，
    不能只取“每个槽的第一行”（否则一帧只剩 1 点，R5.10 首版即腐于此）。
    """
    t = samples[:, 0]
    slot = np.floor((t - t[0]) * float(decim_hz)).astype(np.int64)
    _, first = np.unique(slot, return_index=True)
    keep_t = t[np.sort(first)]
    return samples[np.isin(t, keep_t)]


def _circular_stats(thetas_deg, weights):
    """周期 180° 的圆周均值与标准差（度）。"""
    a = np.radians(np.asarray(thetas_deg, dtype=float) * 2.0)
    w = np.asarray(weights, dtype=float)
    total = float(w.sum())
    if not np.isfinite(total) or total <= 0.0:
        return float("nan"), float("nan"), 0.0
    c = float((w * np.cos(a)).sum() / total)
    s = float((w * np.sin(a)).sum() / total)
    mean_deg = (math.degrees(math.atan2(s, c)) / 2.0) % 180.0
    r = math.hypot(c, s)
    r = min(max(r, 1e-12), 1.0)
    sigma = math.sqrt(max(-math.log(r), 0.0) / 2.0)      # 弧度
    return mean_deg, math.degrees(sigma), r


def estimate_direction_distribution(samples, window_sec=90.0, decim_hz=2.0,
                                    n_theta=36, n_freq=8,
                                    fmin=0.03, fmax=0.50,
                                    min_samples=64, min_span_sec=20.0):
    """估计方向能量分布并返回主浪向。

    参数
    ----
    samples : (N,4) 的 (t,x,y,z)，与 estimate_lse_spectrum 同格式
    window_sec : 只取最后这么多秒
    decim_hz : 抽稀后的帧率
    n_theta : 方向候选数（180° 等分）
    n_freq : 参与波束成形的频率数（对数分布）

    返回 dict：
      valid, dir_deg（主浪向，能量质心）, spread_deg（方向展度）, coherence
      （能量峰值占比）, energy（归一化分布）, thetas_deg, n_samples, span_sec
    """
    out = dict(valid=False, dir_deg=float("nan"), spread_deg=float("nan"),
               coherence=float("nan"), energy=np.zeros(0), thetas_deg=np.zeros(0),
               n_samples=0, span_sec=0.0, dir_deg_peak=float("nan"))
    if samples is None:
        return out
    s = np.asarray(samples, dtype=float)
    if s.ndim != 2 or s.shape[0] == 0 or s.shape[1] < 4:
        return out
    ok = np.isfinite(s).all(axis=1)
    if not ok.any():
        return out
    s = s[ok]
    order = np.argsort(s[:, 0], kind="mergesort")
    s = s[order]
    if float(window_sec) > 0.0:
        cutoff = float(s[-1, 0]) - float(window_sec)
        s = s[s[:, 0] >= cutoff]
    s = _decimate_frames(s, decim_hz)
    if s.shape[0] < max(int(min_samples), 4 * n_theta):
        return out
    t = s[:, 0] - s[0, 0]
    span = float(t[-1])
    if span < float(min_span_sec):
        return out
    x, y, z = s[:, 1], s[:, 2], s[:, 3]
    zz = float(z.dot(z))
    if zz <= 1e-18:
        return out

    thetas = np.arange(0.0, 180.0, 180.0 / int(n_theta))
    cos_t, sin_t = np.cos(np.radians(thetas)), np.sin(np.radians(thetas))
    energy = np.zeros(thetas.size, dtype=float)
    freqs = np.geomspace(max(1e-3, float(fmin)), max(float(fmin) * 1.01, float(fmax)),
                         int(n_freq))
    for f in freqs:
        om = 2.0 * math.pi * float(f)
        k = om * om / G
        u = np.outer(x, cos_t) + np.outer(y, sin_t)          # (n, n_theta)
        ph = t[:, None] * om - k * u
        A = np.empty((t.size, 2 * thetas.size), dtype=float)
        A[:, 0::2] = np.cos(ph)
        A[:, 1::2] = np.sin(ph)
        try:
            coef, *_ = np.linalg.lstsq(A, z, rcond=None)
        except np.linalg.LinAlgError:
            continue
        a, b = coef[0::2], coef[1::2]
        energy += 0.5 * (a * a + b * b)

    total = float(energy.sum())
    if not np.isfinite(total) or total <= 1e-18:
        return out
    energy_norm = energy / total

    dir_deg, spread_deg, _ = _circular_stats(thetas, energy_norm)
    peak = float(energy_norm.max())
    out.update(valid=True, dir_deg=dir_deg, spread_deg=spread_deg,
               coherence=peak, energy=energy_norm, thetas_deg=thetas,
               n_samples=int(t.size), span_sec=span,
               dir_deg_peak=float(thetas[int(np.argmax(energy))]))
    return out
