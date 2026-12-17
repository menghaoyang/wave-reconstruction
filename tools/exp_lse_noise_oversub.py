#!/usr/bin/env python3
"""R6.23 决定性判定：LSE 的噪声方差估计是否**过扣**，以及怎么修。

用现场实录的 /livox/lidar_compensated（300 s），做三件事：

  1. 用现场口径（79 点/帧、2 Hz）重建 LSE 输入；
  2. 打印 `_estimate_point_noise` 给出的 σ_n²、`_remove_static_surface` 的
     m0_cell，以及外部参考 m0_ref = (4σ_CSV/4)²；
  3. 看 m0_cell − m0_ref（真实噪声贡献）与 σ_n²_est 的比值 —— **这就是过扣倍数**。

然后扫「噪声扣除系数 k」与「噪声估计方式」，看哪个能把 Hm0 拉回参考值。
"""
import csv
import glob
import math
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_reconstruction_method_lse_spec as L  # noqa: E402

BAG = "/tmp/lse_probe_comp.bag"
CSV = "/home/ouc/wave_data/2026-11-23_153544/wave_estimators_part000.csv"
NPTS = 79
DECIM = 0.5
WIN = 300.0


def load_comp(bag_path, win=WIN, npts=NPTS, decim=DECIM):
    import rosbag
    from sensor_msgs import point_cloud2 as pc2
    from rospy import Time as RTime
    b = rosbag.Bag(bag_path)
    start = RTime.from_sec(float(b.get_end_time() - win))
    frames, last = [], None
    for _, msg, t in b.read_messages(
            topics=["/livox/lidar_compensated"], start_time=start):
        hs = msg.header.stamp.to_sec()
        ts = hs if hs > 0 else t.to_sec()
        if last is not None and (ts - last) < decim:
            continue
        a = np.array([[p[0], p[1], p[2]] for p in
                      pc2.read_points(msg, field_names=("x", "y", "z"),
                                      skip_nans=True)], dtype=np.float64)
        if a.shape[0] < 8:
            continue
        last = ts
        if a.shape[0] > npts:
            a = a[np.linspace(0, a.shape[0] - 1, npts).astype(np.int64)]
        blk = np.empty((a.shape[0], 4))
        blk[:, 0] = ts
        blk[:, 1:] = a
        frames.append(blk)
    b.close()
    return np.vstack(frames) if frames else None


def csv_ref(t_lo, t_hi):
    """取 CSV 在 [t_lo,t_hi] 内 hs_ts_4sigma_m 的中位（独立参考口径）。"""
    rows = list(csv.DictReader(open(CSV)))
    v = []
    for r in rows:
        try:
            tt = float(r["t_sec"])
            h = float(r["hs_ts_4sigma_m"])
        except Exception:
            continue
        if t_lo <= tt <= t_hi and np.isfinite(h) and h > 0:
            v.append(h)
    return (float(np.median(v)), len(v)) if v else (float("nan"), 0)


def main():
    if not os.path.exists(BAG):
        print("✗ 缺 %s（先录 /livox/lidar_compensated）" % BAG)
        return
    smp = load_comp(BAG)
    if smp is None:
        print("✗ 无数据")
        return
    t, x, y, z = smp[:, 0], smp[:, 1], smp[:, 2], smp[:, 3]
    nf = int(np.unique(np.round(t, 6)).size)
    print("=" * 78)
    print("现场补偿点云 %d 行 / %d 帧 / %.0f s / 每帧 %.0f 点"
          % (smp.shape[0], nf, t[-1] - t[0], smp.shape[0] / nf))
    print("  z: std=%.4f  mean=%.3f" % (z.std(), z.mean()))
    print("=" * 78)

    h4, n4 = csv_ref(t[0], t[-1])
    m0_ref = (h4 / 4.0) ** 2 if np.isfinite(h4) else float("nan")
    print("\n① 独立参考（CSV 时域 4σ，n=%d 行）" % n4)
    print("   4σ_ref = %.4f m  ⇒ m0_ref = %.5f m²" % (h4, m0_ref))

    print("\n② 现有噪声估计与 m0")
    s2_noise, n_fr = L._estimate_point_noise(t, x, y, z, min_pts=6)
    print("   _estimate_point_noise: σ_n² = %.5f m²  (σ_n = %.4f m, %d 帧)"
          % (s2_noise, math.sqrt(max(s2_noise, 0.0)), n_fr))
    m0_cell, info = None, None
    z_res, m0_cell, info = L._remove_static_surface(t, x, y, z, cell_m=1.0)
    print("   _remove_static_surface: m0_cell = %.5f m²  (格=%d, 有效=%d)"
          % (m0_cell, info.get("n_cells", 0), info.get("n_valid_cells", 0)))
    print("   现有 m0_used = m0_cell − σ_n² = %.5f ⇒ Hm0 = %.4f"
          % (m0_cell - s2_noise, 4 * math.sqrt(max(m0_cell - s2_noise, 0))))
    print("   参考 Hm0 = %.4f（误差 %+.1f%%）"
          % (h4, 100 * ((4 * math.sqrt(max(m0_cell - s2_noise, 0))) / h4 - 1)))

    print("\n③ 真实噪声贡献 vs 估计值（过扣倍数）")
    if np.isfinite(m0_ref):
        true_noise = m0_cell - m0_ref
        print("   m0_cell − m0_ref = %.5f m²（真实噪声贡献）" % true_noise)
        print("   σ_n²_est          = %.5f m²（估计值）" % s2_noise)
        if true_noise > 0:
            print("   ⇒ 过扣倍数 = %.2f×  （理想应为 1.00×）"
                  % (s2_noise / true_noise))
            print("   ⇒ 建议扣除系数 k = %.3f" % (true_noise / s2_noise))

    print("\n④ 扣除系数 k 扫描：Hm0 = 4√(m0_cell − k·σ_n²)")
    print("   %-10s %10s %10s" % ("k", "Hm0", "vs 参考"))
    for k in (0.0, 0.25, 0.4, 0.5, 0.6, 0.674, 0.8, 1.0):
        m0 = m0_cell - k * s2_noise
        if m0 <= 0:
            continue
        hm = 4 * math.sqrt(m0)
        print("   %-10.3f %10.4f %10s"
              % (k, hm, "%.1f%%" % (100 * (hm / h4 - 1)) if np.isfinite(h4) else "-"))

    print("\n⑤ 另一种噪声估计：时间高频残差（帧内空间去趋势不参与）")
    # 对每个 (x,y) 1 m 格的时间序列做 3 点滑动差分，差分方差/2 即白噪声方差
    ix = np.floor(x).astype(np.int64)
    iy = np.floor(y).astype(np.int64)
    tq = np.round(t, 6)
    key = (np.unique(tq, return_inverse=True)[1].astype(np.int64) * 1000003
           + ix * 1009 + iy)
    uk, inv = np.unique(key, return_inverse=True)
    nk = uk.size
    cnt = np.bincount(inv, minlength=nk)
    s1 = np.bincount(inv, weights=z, minlength=nk)
    s2 = np.bincount(inv, weights=z * z, minlength=nk)
    single = cnt == 1
    print("   (格,帧) 组数=%d，其中单点组=%d (%.1f%%)"
          % (nk, single.sum(), 100 * single.mean()))
    # 用帧间同格差分：需要同格多帧。按格聚合时间序列
    cell = (uk % 1000003) // 1009
    zc = s1 / np.maximum(cnt, 1)
    order = np.argsort(cell, kind="mergesort")
    cs, zs_ = cell[order], zc[order]
    bnd = np.flatnonzero(np.diff(cs)) + 1
    dif_vars = []
    for g in np.split(zs_, bnd):
        if g.size >= 12:
            d = np.diff(g)
            dif_vars.append(float(np.var(d, ddof=1)) / 2.0)
    if dif_vars:
        print("   帧间差分法 σ_n² = %.5f m²（σ_n=%.4f m），格数=%d"
              % (np.median(dif_vars), math.sqrt(np.median(dif_vars)),
                 len(dif_vars)))
        print("   ⚠ 差分法含波面自身演化，对上界估计；仅作交叉校验")


if __name__ == "__main__":
    main()
