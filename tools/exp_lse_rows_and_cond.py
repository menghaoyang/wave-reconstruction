#!/usr/bin/env python3
"""R6.20 实验：①提高 lse_max_rows_total 对 CPU/内存/精度的影响；②Stage-B 病态本质。

用法：
    python3 tools/exp_lse_rows_and_cond.py            # 全部
    python3 tools/exp_lse_rows_and_cond.py cond       # 只做条件数分析
    python3 tools/exp_lse_rows_and_cond.py rows       # 只做点数扫描
    python3 tools/exp_lse_rows_and_cond.py mem        # 只估算内存
"""
import math
import os
import sys
import time

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(_HERE),
                                "src", "chapter10_tutorials", "src"))

import wave_reconstruction_method_lse_spec as L  # noqa: E402
from wave_reconstruction_method_dir_lse import _design  # noqa: E402

G = 9.81
FOV_X, FOV_Y = 40.0, 3.0


def make_cloud(hs, tp, th_deg, tilt_deg, noise, n_pts, dur=300.0, n_fr=600,
               seed=1):
    rng = np.random.default_rng(seed)
    th = math.radians(th_deg)
    comps = []
    for _ in range(9):
        f = rng.normal(1.0 / tp, 0.07 / tp)
        om = 2.0 * math.pi * f
        comps.append((om, om * om / G, rng.uniform(0, 2 * math.pi), rng.normal()))
    T, X, Y, Z = [], [], [], []
    for i in range(n_fr):
        tt = i * dur / n_fr
        x = rng.uniform(0.0, FOV_X, n_pts)
        y = rng.uniform(0.0, FOV_Y, n_pts)
        s = x * math.cos(th) + y * math.sin(th)
        T.append(np.full(n_pts, tt))
        X.append(x)
        Y.append(y)
        Z.append(sum(a * np.sin(om * tt - k * s + ph)
                     for om, k, ph, a in comps))
    Z = np.concatenate(Z)
    Z = Z / np.std(Z) * hs / 4.0
    X = np.concatenate(X)
    Y = np.concatenate(Y)
    T = np.concatenate(T)
    Z = Z + math.tan(math.radians(tilt_deg)) * (X - FOV_X / 2.0)
    if noise > 0:
        Z = Z + rng.normal(0.0, noise, Z.size)
    return np.column_stack([T + 1.7e9, X, Y, Z])


# ─────────────────────────── ① 条件数分析 ───────────────────────────
def stage_b_matrix(n_pts=14, n_fr=600, dur=300.0, tp=16.0, th_deg=45.0,
                   fmin=0.03, fmax=0.50, nf=60, seed=1):
    """构造 Stage-B 的设计矩阵 A（N × 2·nf），t/u 用真实采样几何。"""
    smp = make_cloud(hs=0.20, tp=tp, th_deg=th_deg, tilt_deg=0.0, noise=0.0,
                     n_pts=n_pts, n_fr=n_fr, dur=dur, seed=seed)
    blk = L._blocks_mean(smp, 2.0)
    t = blk[:, 0] - blk[:, 0][0]
    x, y, z = blk[:, 1], blk[:, 2], blk[:, 3]
    th = math.radians(th_deg)
    u = x * math.cos(th) + y * math.sin(th)
    f = fmin + (fmax - fmin) * np.arange(nf) / float(max(nf - 1, 1))
    om = 2.0 * math.pi * f
    ks = om * om / G
    ph = t[:, None] * om[None, :] - u[:, None] * ks[None, :]
    A = np.empty((t.size, 2 * nf), dtype=np.float64)
    A[:, 0::2] = np.cos(ph)
    A[:, 1::2] = np.sin(ph)
    return A, f, u, t


def cmd_cond():
    print("=" * 78)
    print("① Stage-B 设计矩阵条件数（真实采样几何：%g m × %g m，%.0f s）"
          % (FOV_X, FOV_Y, 300.0))
    print("=" * 78)
    for n_pts in (14, 474):
        A, f, u, t = stage_b_matrix(n_pts=n_pts)
        print("\n每帧 %d 点 ⇒ N=%d 行，2·nf=%d 列" % (n_pts, A.shape[0], A.shape[1]))
        sv = np.linalg.svd(A, compute_uv=False)
        sv = sv[sv > 0]
        print("  s_max=%.3e  s_min=%.3e  cond=%.3e" % (sv[0], sv[-1], sv[0] / sv[-1]))
        for tol in (1e-1, 1e-2, 1e-4, 1e-6):
            r = int(np.sum(sv > tol * sv[0]))
            print("  在 rcond=%.0e 下有效秩 = %3d / %d" % (tol, r, sv.size))
        # 空间相位跨度：k·(u_max-u_min)，决定列是否可分
        us = float(u.max() - u.min())
        print("  视场沿传播方向的跨度 u_span = %.1f m" % us)
        for fv in (0.03, 0.10, 0.25, 0.50):
            k = (2 * math.pi * fv) ** 2 / G
            lam = 2 * math.pi / k
            print("    f=%.2f Hz → λ=%7.1f m, λ/u_span=%6.2f, 空间相位跨度=%.3f rad"
                  % (fv, lam, lam / us, k * us))
        # 直接看：低频段相邻列的夹角
        print("  相邻频率列的相关性（cos 夹角，1.000 表示不可分）：")
        An = A / np.maximum(np.linalg.norm(A, axis=0, keepdims=True), 1e-30)
        C = An.T @ An
        for j in (0, 5, 15, 30, 55):
            if j + 1 < len(f):
                print("    f=%.3f→%.3f Hz : |<a_j,a_{j+1}>| = %.6f"
                      % (f[j], f[j + 1], abs(C[2 * j, 2 * (j + 1)])))


# ─────────────────────────── ② 点数扫描 ───────────────────────────
def _budget(rows_total, max_frames=632):
    return max(1, rows_total // max_frames)


def cmd_mem():
    print("=" * 78)
    print("② 内存估算")
    print("=" * 78)
    print("%12s %12s %12s %14s %14s" %
          ("rows_total", "点/帧", "缓冲行数", "缓冲内存(float64)", "LSE 单次输入"))
    for rt in (9000, 50000, 150000, 300000, 600000):
        ppf = min(_budget(rt), 1200)
        rows = ppf * 632
        mb = rows * 3 * 8 / 1e6
        print("%12d %12d %12d %12.2f MB %12.2f MB（4 列）"
              % (rt, ppf, rows, mb, rows * 4 * 8 / 1e6))
    print("\n注：`_lse_points_budget` 还受 lse_max_points_per_frame=1200 与密度目标"
          "\n    lse_points_per_m2=10 × 占用格 112 = 1120 点/帧 双击上限。")


def cmd_rows(reps=1):
    print("=" * 78)
    print("③ 精度 + 耗时 vs 每帧点数（真值 Hs=0.20 / Tp=16 / dir=45°）")
    print("=" * 78)
    print("%7s %8s %9s %9s %9s %9s %10s" %
          ("点/帧", "Hm0", "err%", "Tp", "dir", "耗时(s)", "m0/真"))
    true_m0 = (0.20 / 4.0) ** 2
    for ppf in (14, 50, 150, 474):
        smp = make_cloud(hs=0.20, tp=16.0, th_deg=45.0, tilt_deg=1.0,
                         noise=0.044, n_pts=ppf)
        L._DIR_CACHE["t"] = -1e18
        L._DIR_CACHE["dir_deg"] = None
        t0 = time.perf_counter()
        r = L.estimate_lse_spectrum(smp, window_sec=300.0,
                                    dir_cache_enable=False,
                                    static_remove_cell_m=1.0, nf_max=60)
        dt = time.perf_counter() - t0
        print("%7d %8.3f %+9.1f %9.2f %9.1f %9.2f %10.2f"
              % (ppf, r["hm0_m"], 100 * (r["hm0_m"] / 0.20 - 1), r["tp_s"],
                 r["dir_deg"], dt, r.get("m0_used", float("nan")) / true_m0))


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    if what in ("all", "cond"):
        cmd_cond()
    if what in ("all", "mem"):
        print()
        cmd_mem()
    if what in ("all", "rows"):
        print()
        cmd_rows()
