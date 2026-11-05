#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""集合谱 Hm0 偏低：验证"自由度/凹性 + 记录长度"双机理（2026-11-01）

假设 H1（凹性/Jensen）：Hm0 = 4√m̂0，而 m̂0 是 χ² 型随机量，
    E[√m̂0] < √E[m̂0]；自由度 ν 越低偏差越大。
    且 χ² 右偏 ⇒ median(Hm0) < mean(Hm0)，故"取末端中位数"会再压一层。
假设 H2（记录长度）：段长 < 最长拍周期时样本方差未收敛。
    h40 涌浪群 T=18.4~22.4 s，差频 0.00287 Hz ⇒ 拍周期 348 s > 段长 295 s。

判据：若"增加段数（缩短 seg / 延长缓存）"能使偏差单调收敛到 0，则 H1 成立；
      若延长记录而段长不变仍不收敛，则 H2 成立。

用法：python3 -u tools/diag_collspec_rootcause2.py
"""
import math
import numpy as np

G_ACC = 9.81


def ochi_two_peak(hs, tp1, seed=0, dir_deg=45.0):
    rng = np.random.RandomState(seed)
    periods = []
    for base in (tp1, 2.0 * tp1):
        periods += list(base * np.array([0.90, 0.95, 1.00, 1.05, 1.10]))
    periods = np.array(periods, float)
    n = periods.size
    amp = np.full(n, hs / (4.0 * math.sqrt(n / 2.0)))
    om = 2 * np.pi / periods
    k = om ** 2 / G_ACC
    th = math.radians(dir_deg)
    return dict(amp=amp, om=om, kx=k * math.cos(th), ky=k * math.sin(th),
                phi=rng.uniform(0, 2 * np.pi, n))


def eta_at(w, pts, t):
    pts = np.atleast_2d(pts)
    t = np.atleast_1d(np.asarray(t, float))
    ph = (w["kx"][:, None, None] * pts[None, :, 0][:, :, None]
          + w["ky"][:, None, None] * pts[None, :, 1][:, :, None]
          - w["om"][:, None, None] * t[None, None, :]
          + w["phi"][:, None, None])
    return (w["amp"][:, None, None] * np.sin(ph)).sum(axis=0)


def make_series(w, fs_proc, dur, half=1.0, n_pts=4, mode="ideal", seed=0):
    rng = np.random.RandomState(seed + 777)
    tg = np.arange(int(dur * fs_proc)) / fs_proc
    if mode == "ideal":
        z = eta_at(w, np.zeros((1, 2)), tg)[0, :]
        return [[(t, float(v)) for t, v in zip(tg, z)]]
    # 单探针、每帧 1 个随机点（复现实测 n_probes_used == 1）
    s = [(t, float(eta_at(w, rng.uniform(-half, half, (1, 2)), t)[0, 0])) for t in tg]
    return [s]


def probe_spectrum(series_list, seg_sec, overlap=0.5):
    """照抄线上实现，返回 (Hm0, 段数)。"""
    dt_ref, n_seg = None, None
    for s in series_list:
        if len(s) < 64:
            continue
        ta = np.array([t for t, _ in s], float)
        if ta[-1] - ta[0] < seg_sec:
            continue
        dt_ref = min(0.5, max(0.05, float(np.median(np.diff(ta)))))
        break
    if dt_ref is None:
        return None
    n_seg = max(64, int(round(seg_sec / dt_ref)))
    uni = []
    for s in series_list:
        if len(s) < 64:
            continue
        ta = np.array([t for t, _ in s], float)
        za = np.array([z for _, z in s], float)
        if ta[-1] - ta[0] < seg_sec:
            continue
        tg = np.arange(ta[0], ta[-1], dt_ref)
        zg = np.interp(tg, ta, za)
        uni.append(zg - zg.mean())
    if not uni:
        return None
    fs = 1.0 / dt_ref
    win = np.hanning(n_seg)
    ws = float(np.sum(win ** 2))
    step = max(1, int(round(n_seg * (1 - overlap))))
    specs = []
    for zg in uni:
        pos = 0
        while pos + n_seg <= zg.size:
            seg = zg[pos:pos + n_seg]
            zf = np.fft.rfft((seg - seg.mean()) * win)
            specs.append(2.0 * np.abs(zf) ** 2 / (fs * ws))
            pos += step
    if not specs:
        return None
    S = np.mean(np.vstack(specs), axis=0)
    df = fs / float(n_seg)
    m0 = float(np.sum(S) * df)
    return 4.0 * math.sqrt(max(m0, 0.0)), len(specs)


def sweep(hs, tp1, seg_list, dur_list, seeds=30, fs_proc=4.0):
    print(f"\n=== Hs={hs} m  Tp1={tp1} s  Tp2={2*tp1} s ===")
    print(f"{'段长s':>6}{'记录s':>7}{'段数':>6}{'mean%':>9}{'median%':>9}{'std%':>8}")
    cache = {}
    for dur in dur_list:
        for sd in range(seeds):
            w = ochi_two_peak(hs, tp1, seed=sd)
            for mode in ("ideal", "single"):
                cache[(dur, sd, mode)] = make_series(w, fs_proc, dur, mode=mode, seed=sd)
    for seg in seg_list:
        for dur in dur_list:
            out = {}
            for mode in ("ideal", "single"):
                e, ns = [], []
                for sd in range(seeds):
                    r = probe_spectrum(cache[(dur, sd, mode)], seg)
                    if r is None:
                        continue
                    e.append(100 * (r[0] - hs) / hs)
                    ns.append(r[1])
                if e:
                    out[mode] = (np.mean(e), np.median(e), np.std(e), np.mean(ns))
            if not out:
                continue
            i = out.get("ideal")
            s = out.get("single")
            if i:
                print(f"{seg:>6.0f}{dur:>7.0f}{i[3]:>6.0f}{i[0]:>+9.1f}{i[1]:>+9.1f}{i[2]:>8.1f}   <- L0 理想")
            if s:
                print(f"{'':>6}{'':>7}{s[3]:>6.0f}{s[0]:>+9.1f}{s[1]:>+9.1f}{s[2]:>8.1f}   <- L1 单探针随机(实测同构)")


if __name__ == "__main__":
    print("=" * 78)
    print("段数/记录长度对集合谱 Hm0 偏差的影响（Hann-Welch，50% 重叠，4 Hz）")
    print("=" * 78)
    segs = [60.0, 120.0, 200.0, 295.0]
    durs = [300.0, 900.0]
    sweep(4.0, 10.20, segs, durs)
    sweep(1.0, 5.10, segs, durs)
