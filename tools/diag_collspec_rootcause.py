#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""集合谱 Hm0 系统偏低 —— 逐层剥离的数值实验（2026-11-01）

目的：不靠推理，用与线上完全同构的最小仿真，定量分离"集合谱 Hm0 为何低"的
四个候选机理，并验证一个替代方案是否能把偏差消掉。

线上链路（`wave_reconstruction_method_probe_grid.py`）：
    每帧点云 → 分到 N 个探针盒 → 盒内 median/mean → 每盒一条 z(t) 序列
    → `_probe_spectrum`：Hann 周期图、seg_sec=295、overlap=0.5、跨探针跨段平均
    → m0 = Σ S·df，Hm0 = 4√m0

候选机理：
    M1 空间平均（盒内多点平均 → 2J1(kr)/(kr) 低通）
    M2 每帧随机位置（每分量乘随机复增益 G_j(t) → 相位调制）
    M3 探针空帧（2×2 m 分 4 盒、4 点/帧 → 每盒空帧率 ~37%，插值削峰）
    M4 分段数不足（窗口 300 s vs 段长 295 s → 每探针仅 1 段，方差大）

对照链路：
    L0 理想      固定点 (0,0) 以重建帧率连续采样（参考）
    L1 现状      4 盒 × 盒内 median(随机点) → 集合谱      ← 线上实现
    L2 盒均值    4 盒 × 盒内 mean(随机点)
    L3 单点随机  1 序列 × 每帧 1 个随机点（|G|=1，隔离 M1）
    L4 固定位置  4 盒 × 盒内固定位置点（每帧同位，隔离 M2）
    L5 平面拟合  全部 4 点 LS 拟合平面 → 原点截距（候选解）
    L6 全点平均  全部 4 点直接平均（不用盒）

用法：python3 -u tools/diag_collspec_rootcause.py
"""
import math
import numpy as np

G_ACC = 9.81


# ---------------------------------------------------------------- 波场生成
def ochi_two_peak(hs, tp1, n_per_peak=5, dir_deg=45.0, seed=0):
    """与生成端同构：两群各 n 根等幅线谱（群内 Tp±10%），总能量 Hs²/16。"""
    rng = np.random.RandomState(seed)
    tp2 = 2.0 * tp1
    periods = []
    for base in (tp1, tp2):
        periods += list(base * np.array([0.90, 0.95, 1.00, 1.05, 1.10])[:n_per_peak])
    periods = np.array(periods, dtype=float)
    n = periods.size
    amp = np.full(n, hs / (4.0 * math.sqrt(n / 2.0)))   # n·A²/2 = Hs²/16
    om = 2.0 * math.pi / periods
    k = om ** 2 / G_ACC
    phi = rng.uniform(0, 2 * math.pi, n)
    th = math.radians(dir_deg)
    return dict(amp=amp, om=om, k=k, phi=phi, kx=k * math.cos(th), ky=k * math.sin(th),
                hs=hs, tp1=tp1, tp2=tp2, n=n)


def eta(w, x, y, t):
    """线性行波叠加，x/y/t 可广播。"""
    phase = (np.outer(w["kx"], x) + np.outer(w["ky"], y)
             - np.outer(w["om"], t) + w["phi"][:, None])
    return (w["amp"] * np.sin(phase)).sum(axis=0)


def eta_at(w, pts, t):
    """pts: (N,2)；t: 标量或 1-D。返回 (N, n_t)。"""
    pts = np.atleast_2d(pts)
    t = np.atleast_1d(np.asarray(t, dtype=float))
    phase = (w["kx"][:, None, None] * pts[None, :, 0][:, :, None]
             + w["ky"][:, None, None] * pts[None, :, 1][:, :, None]
             - w["om"][:, None, None] * t[None, None, :]
             + w["phi"][:, None, None])
    return (w["amp"][:, None, None] * np.sin(phase)).sum(axis=0)


# ------------------------------------------------- 与线上同构的集合谱估计
def probe_spectrum(series_list, seg_sec=295.0, overlap=0.5,
                   min_period=1.0, max_period=30.0):
    """严格照抄 `_probe_spectrum` 的实现（含 dt_ref 钳位、单段退化行为）。"""
    dt_ref = None
    for series in series_list:
        if series is None or len(series) < 64:
            continue
        t_arr = np.array([t for t, _ in series], dtype=float)
        if t_arr[-1] - t_arr[0] < seg_sec:
            continue
        d_med = float(np.median(np.diff(t_arr)))
        dt_ref = min(0.5, max(0.05, d_med))
        break
    if dt_ref is None:
        return None
    n_seg = max(64, int(round(seg_sec / dt_ref)))
    uniform = []
    for series in series_list:
        if series is None or len(series) < 64:
            continue
        t_arr = np.array([t for t, _ in series], dtype=float)
        z_arr = np.array([z for _, z in series], dtype=float)
        if t_arr.size < 2 or t_arr[-1] - t_arr[0] < seg_sec:
            continue
        tg = np.arange(t_arr[0], t_arr[-1], dt_ref)
        zg = np.interp(tg, t_arr, z_arr)
        uniform.append(zg - float(np.mean(zg)))
    if not uniform:
        return None
    fs = 1.0 / dt_ref
    win = np.hanning(n_seg)
    win_sum_sq = float(np.sum(win ** 2))
    specs, n_used, n_seg_per_probe = [], 0, []
    step = max(1, int(round(n_seg * (1.0 - float(overlap)))))
    for zg in uniform:
        pos, cnt = 0, 0
        while pos + n_seg <= zg.size:
            seg = zg[pos: pos + n_seg]
            zf = np.fft.rfft((seg - float(np.mean(seg))) * win)
            specs.append(2.0 * np.abs(zf) ** 2 / (fs * win_sum_sq))
            pos += step
            n_used += 1
            cnt += 1
        n_seg_per_probe.append(cnt)
        if step >= n_seg:
            break
    if not specs:
        return None
    S = np.mean(np.vstack(specs), axis=0)
    freqs = np.fft.rfftfreq(n_seg, dt_ref)
    df = fs / float(n_seg)
    m0 = float(np.sum(S) * df)
    return dict(hm0=4.0 * math.sqrt(max(m0, 0.0)), m0=m0, n_probes=len(uniform),
                n_used=n_used, n_seg_per_probe=n_seg_per_probe, freqs=freqs, S=S)


# ---------------------------------------------------------------- 各条链路
def build_series(w, fs_proc, dur, half=1.0, n_pts=4, n_box=2, seed=0, mode="box_median",
                 fixed_pts=None):
    """构造探针序列。返回 series_list（每元素 [(t,z), ...]）。"""
    rng = np.random.RandomState(seed + 1000)
    n_frame = int(dur * fs_proc)
    tgrid = np.arange(n_frame) / fs_proc

    if mode == "ideal":                      # L0 固定点连续
        z = eta_at(w, np.zeros((1, 2)), tgrid)[0, :]
        return [[(t, float(zz)) for t, zz in zip(tgrid, z)]]

    if mode == "single_random":              # L3 每帧 1 随机点
        s = [(tt, float(eta_at(w, rng.uniform(-half, half, (1, 2)), tt)[0, 0]))
             for tt in tgrid]
        return [s]

    if mode == "all_mean":                   # L6 全点平均
        s = []
        for tt in tgrid:
            p = rng.uniform(-half, half, (n_pts, 2))
            s.append((tt, float(np.mean(eta_at(w, p, tt)[:, 0]))))
        return [s]

    # 其余需要"盒"的链路
    n_b = n_box * n_box
    series = [[] for _ in range(n_b)]

    for tt in tgrid:
        if mode == "plane_fit":              # L5 LS 平面 → 原点截距
            p = rng.uniform(-half, half, (n_pts, 2))
            zz = eta_at(w, p, tt)[:, 0]
            A = np.column_stack([np.ones(n_pts), p[:, 0], p[:, 1]])
            coef, *_ = np.linalg.lstsq(A, zz, rcond=None)
            series[0].append((tt, float(coef[0])))
            continue

        p = fixed_pts if (mode == "fixed_pos" and fixed_pts is not None) \
            else rng.uniform(-half, half, (n_pts, 2))
        zz = eta_at(w, p, tt)[:, 0]

        bi = np.clip(((p[:, 0] + half) / (2 * half) * n_box).astype(int), 0, n_box - 1)
        bj = np.clip(((p[:, 1] + half) / (2 * half) * n_box).astype(int), 0, n_box - 1)
        idx = bi * n_box + bj
        for k in range(len(series)):
            m = idx == k
            if not m.any():
                continue                     # 该盒本帧无点 → 序列出现空洞
            zv = float(np.mean(zz[m])) if mode == "box_mean" else float(np.median(zz[m]))
            series[k].append((tt, zv))
    return series


def run_case(hs, tp1, label, seeds=10, fs_proc=4.0, dur=300.0, seg_sec=295.0, overlap=0.5):
    rows = {}
    ideal_ref = None
    for mode in ("ideal", "box_median", "box_mean", "single_random", "fixed_pos",
                 "plane_fit", "all_mean"):
        errs, nprb, nseg = [], [], []
        for sd in range(seeds):
            w = ochi_two_peak(hs, tp1, seed=sd)
            fp = np.random.RandomState(sd).uniform(-1.0, 1.0, (4, 2))
            sl = build_series(w, fs_proc, dur, seed=sd, mode=mode, fixed_pts=fp)
            r = probe_spectrum(sl, seg_sec=seg_sec, overlap=overlap)
            if r is None:
                continue
            errs.append(100.0 * (r["hm0"] - hs) / hs)
            nprb.append(r["n_probes"])
            nseg.append(r["n_used"])
        if errs:
            rows[mode] = (float(np.mean(errs)), float(np.std(errs)), float(np.mean(nprb)),
                          float(np.mean(nseg)))
    return rows


if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True)
    print("=" * 84)
    print("集合谱 Hm0 误差逐层剥离（2×2 m 视场、4 点/帧、4 Hz、300 s 窗、seg=295 s/ov=0.5）")
    print("=" * 84)
    for hs, tp1 in ((4.0, 10.20), (1.0, 5.10)):
        rows = run_case(hs, tp1, f"h{int(hs*10):02d}")
        print(f"\n--- Hs={hs} m, Tp1={tp1} s, Tp2={2*tp1} s ---")
        print(f"{'链路':<34}{'Hm0误差%':>12}{'std%':>8}{'探针数':>8}{'段数':>6}")
        name = {
            "ideal": "L0 理想固定点连续采样",
            "box_median": "L1 4盒×盒内median（现状）",
            "box_mean": "L2 4盒×盒内mean",
            "single_random": "L3 单序列×每帧1随机点",
            "fixed_pos": "L4 4盒×盒内固定位置",
            "plane_fit": "L5 平面拟合→原点截距",
            "all_mean": "L6 全4点直接平均",
        }
        for k in ("ideal", "box_median", "box_mean", "single_random", "fixed_pos",
                  "plane_fit", "all_mean"):
            if k in rows:
                m, s, p, g = rows[k]
                print(f"{name[k]:<34}{m:>+12.1f}{s:>8.1f}{p:>8.1f}{g:>6.1f}")
