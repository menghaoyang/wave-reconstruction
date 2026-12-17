#!/usr/bin/env python3
"""R6.31b 验证：m0_spec/m0_used 能否区分 LSE 病态 Tp？

CSV 里 m0_spec/m0_used 全 NaN（未写盘），所以用真实 bag 数据离线跑
estimate_lse_spectrum，逐窗口记录 (tp, m0_spec/m0_used, rss_norm, 波陡自洽性)。

对照判据：
  · rss_norm（已验证不可用，这里复现作证）
  · m0_spec/m0_used（本脚本要验证的）
  · 波陡自洽性（作为"真值"，判断 Tp 是否物理成立）
"""
import math
import os
import sys

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_reconstruction_method_lse_spec as L  # noqa: E402

BAG = "/home/ouc/wave_data/bag/2026-11-25_235404/wave_reconstruction_lidar_0.bag"
G = 9.80665


def load_comp(npts, decim=0.5, dur=300.0, bag=None):
    import rosbag
    from sensor_msgs import point_cloud2 as pc2
    from rospy import Time as RTime
    b = rosbag.Bag(bag or BAG)
    start = RTime.from_sec(float(b.get_end_time() - dur))
    frames, last = [], None
    for _, msg, t in b.read_messages(topics=["/livox/lidar_clean"],
                                     start_time=start):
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


def main():
    if not os.path.exists(BAG):
        print("缺 bag: %s" % BAG)
        return
    print("读取 %s ..." % os.path.basename(BAG))
    smp = load_comp(79)
    if smp is None or smp.shape[0] < 500:
        print("数据不足")
        return
    # 切多个 300 s 子窗（步进 60 s），尽量多取样
    t = smp[:, 0]
    t0, t1 = t[0], t[-1]
    print("数据跨度 %.0f s, %d 行" % (t1 - t0, smp.shape[0]))

    recs = []
    step = 60.0
    k = 0
    while t0 + 300.0 <= t1 + 1e-9 and k < 40:
        sub = smp[(smp[:, 0] >= t0) & (smp[:, 0] <= t0 + 300.0)]
        if sub.shape[0] >= 3000:
            L._DIR_CACHE["t"] = -1e18
            L._DIR_CACHE["dir_deg"] = None
            L._SIGMA_CACHE["t"] = -1e18
            L._SIGMA_CACHE["sigma"] = None
            try:
                o = L.estimate_lse_spectrum(
                    sub, window_sec=300.0, dir_cache_enable=True,
                    static_remove_cell_m=1.0, nf_max=60, sigma_enable=False)
            except Exception:
                o = None
            if o and o.get("valid"):
                tp = o.get("tp_s", float("nan"))
                m0u = float(o.get("m0_used", float("nan")))
                m0s = float(o.get("m0_spec", float("nan")))
                ratio = (m0s / m0u) if (np.isfinite(m0u) and m0u > 0) else float("nan")
                recs.append(dict(
                    t=float(t0), tp=float(tp), hm0=float(o.get("hm0_m", float("nan"))),
                    rss=float(o.get("rss_norm", float("nan"))), ratio=ratio,
                    m0u=m0u, m0s=m0s))
        t0 += step
        k += 1

    if len(recs) < 8:
        print("有效窗口太少 (%d)" % len(recs))
        return
    print("有效窗口: %d 个\n" % len(recs))

    tp = np.array([r["tp"] for r in recs])
    hm0 = np.array([r["hm0"] for r in recs])
    rss = np.array([r["rss"] for r in recs])
    ratio = np.array([r["ratio"] for r in recs])

    # 波陡自洽性（真值判据）
    with np.errstate(invalid="ignore"):
        S = 2 * np.pi * hm0 / (G * tp ** 2)
        ok = np.isfinite(S) & (S >= 1 / 3000.0) & (S <= 1 / 7.0)
    print("%-8s %8s %8s %10s %10s %6s" %
          ("t", "Tp", "Hm0", "rss_norm", "m0s/m0u", "波陡"))
    for r in recs[:20]:
        with np.errstate(invalid="ignore"):
            s = 2 * np.pi * r["hm0"] / (G * r["tp"] ** 2) if r["tp"] > 0 else np.nan
        flag = "✓" if (np.isfinite(s) and 1 / 3000.0 <= s <= 1 / 7.0) else "✗"
        print("%-8.0f %8.3f %8.4f %10.2e %10.3f %6s"
              % (r["t"], r["tp"], r["hm0"], r["rss"], r["ratio"], flag))

    print()
    print("=" * 86)
    print("判据有效性对比（%d 个窗口中 %d 个物理不成立）"
          % (len(recs), (~ok).sum()))
    print("=" * 86)
    good, bad = ok, ~ok
    if good.sum() and bad.sum():
        print("              %12s %12s %8s" % ("成立中位", "不成立中位", "倍数"))
        for name, arr in (("rss_norm", rss), ("m0_spec/m0_used", ratio)):
            a = arr[good & np.isfinite(arr)]
            b = arr[bad & np.isfinite(arr)]
            if a.size and b.size:
                print("%-14s %12.3e %12.3e %8.2f×"
                      % (name, np.median(a), np.median(b),
                         np.median(b) / max(np.median(a), 1e-30)))
    else:
        print("样本不足以对比（成立 %d / 不成立 %d）" % (good.sum(), bad.sum()))
        print("  m0_spec/m0_used 全体: ", np.round(ratio[np.isfinite(ratio)], 3))
        print("  rss_norm 全体: ", rss[np.isfinite(rss)])


if __name__ == "__main__":
    main()
