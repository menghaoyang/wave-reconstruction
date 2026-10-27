#!/usr/bin/env python3
"""离线复现探针采样链路：验证 4*std(探针序列) 相对真值 Hs 的偏差来源。

复现环节：均匀空间采样(4500点/帧) → 背波面按视线夹角保留15% → 12x12探针
半径2m内 median → 10Hz x 300s 时间序列 → 4*std。
"""
import math
import sys

import numpy as np

sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
from wave_irregular_publisher_portable import generate_jonswap_components

G = 9.81
N_POINTS = 4500
RATE = 10.0
DUR = 300.0
LENGTH_X = WIDTH_Y = 50.0
X_MIN, X_MAX = 1.0, 50.0
LIDAR_ORIGIN = np.array([0.0, 0.0, 2.0])
BACKFACE_KEEP = 0.15
NX = NY = 12
RADIUS = 2.0
MIN_PROBE = 4


def eta_of(x, y, t, comps):
    z = np.zeros_like(x, dtype=float)
    for amp, wl, per, dir_deg, phase0 in comps:
        om = 2.0 * math.pi / per
        k = om * om / G
        th = math.radians(dir_deg)
        z += amp * np.sin(k * (x * math.cos(th) + y * math.sin(th)) - om * t + phase0)
    return z


def main(hs=4.0, seed=42, n_probes=12):
    tp = 5.1 * math.sqrt(hs)
    comps = generate_jonswap_components(hs, tp, 5.0, 10, equal_energy=True, seed=seed)
    rng = np.random.default_rng(seed + 1009)
    # 均匀采样点位置（固定，模拟 resample_each_frame=false）
    xs = rng.uniform(0.0, LENGTH_X, N_POINTS)
    ys = rng.uniform(0.0, WIDTH_Y, N_POINTS)
    keep_xy = (xs >= X_MIN) & (xs <= X_MAX)
    xs, ys = xs[keep_xy], ys[keep_xy]
    # 探针中心：12x12 等分（近似分位边界）
    cxs = np.quantile(xs, (np.arange(n_probes) + 0.5) / n_probes)
    cys = np.quantile(ys, (np.arange(n_probes) + 0.5) / n_probes)
    centers = np.array([(cx, cy) for cy in cys for cx in cxs])
    print(f"探针数={centers.shape[0]}  采样点数={xs.size}")

    series = [[] for _ in range(centers.shape[0])]
    t_list = np.arange(0.0, DUR, 1.0 / RATE)
    for t in t_list:
        z = eta_of(xs, ys, t, comps)
        # 背波面：视线向量与法线夹角判定（用解析斜率近似）
        dzdx = np.zeros_like(xs)
        dzdy = np.zeros_like(xs)
        for amp, wl, per, dir_deg, phase0 in comps:
            om = 2.0 * math.pi / per
            k = om * om / G
            th = math.radians(dir_deg)
            ph = k * (xs * math.cos(th) + ys * math.sin(th)) - om * t + phase0
            dzdx += amp * k * math.cos(th) * np.cos(ph)
            dzdy += amp * k * math.sin(th) * np.cos(ph)
        # 视线方向（水平面内指向 LiDAR）
        vx = LIDAR_ORIGIN[0] - xs
        vy = LIDAR_ORIGIN[1] - ys
        nz_ = np.sqrt(vx * vx + vy * vy)
        cos_view = (dzdx * (-vx) + dzdy * (-vy)) / np.maximum(nz_, 1e-9)
        back = cos_view < 0.0
        keep = np.ones(xs.size, dtype=bool)
        idx_back = np.where(back)[0]
        if idx_back.size:
            n_keep = max(1, int(round(idx_back.size * BACKFACE_KEEP)))
            sel = rng.choice(idx_back, size=n_keep, replace=False)
            keep[:] = True
            keep[idx_back] = False
            keep[sel] = True
        xk, yk, zk = xs[keep], ys[keep], z[keep]
        for i, (cx, cy) in enumerate(centers):
            m = (np.abs(xk - cx) <= RADIUS) & (np.abs(yk - cy) <= RADIUS)
            if np.count_nonzero(m) < MIN_PROBE:
                continue
            series[i].append((t, float(np.median(zk[m]))))

    # 分探针与全域估计
    est = []
    for s in series:
        if len(s) < 100:
            continue
        zz = np.array([v for _, v in s])
        est.append(4.0 * zz.std())
    est = np.array(est)
    print(f"Hs输入={hs}  Tp={tp:.2f}s  有效探针={est.size}")
    print(f"  逐探针 4*std: mean={est.mean():.3f}  min={est.min():.3f}  max={est.max():.3f}  偏差={100*(est.mean()-hs)/hs:+.1f}%")
    # 全域融合（各探针中值）
    allz = np.concatenate([np.array([v for _, v in s]) for s in series if len(s) >= 100])
    print(f"  探针汇总 4*std={4.0*allz.std():.3f}  偏差={100*(4.0*allz.std()-hs)/hs:+.1f}%")


if __name__ == "__main__":
    for hs in (0.5, 4.0):
        main(hs)
