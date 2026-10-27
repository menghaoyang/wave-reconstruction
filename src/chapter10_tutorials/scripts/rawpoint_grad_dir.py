#!/usr/bin/env python3
"""原始点云梯度浪向估计器：绕开 128×128 插值网格，逐点邻域平面拟合
累积结构张量，回答“梯度浪向用原始点云能不能算准”。

方法（每帧）：
  1. 对每点取半径 R 内邻居（≥5 个），最小二乘拟合平面 z = a·dx + b·dy + c；
  2. 梯度 g=(a,b)，按邻居数加权累积结构张量 M += w·g·gᵀ；
  3. 跨帧累积 M，主轴方向 θ = 0.5·atan2(2Mxy, Mxx−Myy)（mod 180°）。

数据：R2.10 快照（每 10 s 一帧，~40 帧 ≈ 400 s，与在线 300 s 窗同量级）。
"""
import glob
import json
import os
import sys

import numpy as np

EV = "/home/ouc/catkin_ws/wave_eval"
OUT = "/home/ouc/catkin_ws/src/docs/report/20261019_round210_holes_ext"
RADIUS = 1.5
MIN_NB = 5

CELLS = []
for mode in ("m0", "m1", "m2"):
    for d in (5.0, 45.0, 90.0):
        CELLS.append((f"r210_20261019_102711_{mode}_d{int(d)}_c9", mode, d, "c9"))
# c29 探索臂（29 m 域，45°）
for mode in ("m0", "m1", "m2"):
    CELLS.append((f"r210_20261019_102711_{mode}_d45_c29", mode, 45.0, "c29"))


def plane_fit(px, py, pz):
    """最小二乘平面 z = a·X + b·Y + c（X,Y 为去质心坐标）。返回 (a, b, 残差σ)。"""
    X = px - px.mean()
    Y = py - py.mean()
    A = np.column_stack([X, Y, np.ones_like(X)])
    coef, *_ = np.linalg.lstsq(A, pz, rcond=None)
    res = pz - A @ coef
    return float(coef[0]), float(coef[1]), float(np.std(res))


def cell_direction(snap_dir, radius=RADIUS, min_nb=MIN_NB):
    """对一格快照累积结构张量，返回 (theta_deg, n_frames, n_grad_total)。"""
    files = sorted(glob.glob(snap_dir))
    if not files:
        return None
    M = np.zeros((2, 2))
    n_frames = 0
    n_grad = 0
    for fp in files:
        d = np.load(fp)
        x, y, z = d["x"].astype(float), d["y"].astype(float), d["z"].astype(float)
        n = x.size
        if n < min_nb + 1:
            continue
        # 全对距离矩阵（≤300 点，代价可忽略）
        dx = x[:, None] - x[None, :]
        dy = y[:, None] - y[None, :]
        dist2 = dx * dx + dy * dy
        nb_mask = dist2 < radius * radius
        for i in range(n):
            sel = nb_mask[i]
            sel[i] = False
            if sel.sum() < min_nb:
                continue
            a, b, _ = plane_fit(x[sel], y[sel], z[sel])
            g = np.array([a, b])
            M += sel.sum() * np.outer(g, g)
            n_grad += 1
        n_frames += 1
    if n_grad == 0:
        return None
    theta = 0.5 * np.degrees(np.arctan2(2.0 * M[0, 1], M[0, 0] - M[1, 1]))
    theta = (theta + 180.0) % 180.0
    return float(theta), n_frames, n_grad


def dir_err(est, truth):
    e = abs(est - truth) % 180.0
    return min(e, 180.0 - e)


def convergence(snap_dir, truth, radius=RADIUS):
    """方向估计随帧数的收敛（1,2,4,...,N）。"""
    files = sorted(glob.glob(snap_dir))
    out = []
    k = 1
    while k <= len(files):
        M = np.zeros((2, 2))
        for fp in files[:k]:
            d = np.load(fp)
            x, y, z = d["x"].astype(float), d["y"].astype(float), d["z"].astype(float)
            dx = x[:, None] - x[None, :]
            dy = y[:, None] - y[None, :]
            nb = (dx * dx + dy * dy) < radius * radius
            for i in range(x.size):
                sel = nb[i].copy(); sel[i] = False
                if sel.sum() < MIN_NB:
                    continue
                a, b, _ = plane_fit(x[sel], y[sel], z[sel])
                M += sel.sum() * np.outer([a, b], [a, b])
        theta = 0.5 * np.degrees(np.arctan2(2.0 * M[0, 1], M[0, 0] - M[1, 1]))
        theta = (theta + 180.0) % 180.0
        out.append((k, dir_err(theta, truth)))
        k *= 2
    return out


def main():
    results = []
    for cell, mode, d, arm in CELLS:
        snap_dir = f"{EV}/{cell}_snaps"
        r = cell_direction(f"{snap_dir}/snap_*.npz")
        if r is None:
            print(f"  {cell}: 无快照")
            continue
        theta, nfr, ngrad = r
        e = dir_err(theta, d)
        results.append(dict(cell=cell, mode=mode, arm=arm, truth=d,
                            theta=theta, err=e, n_frames=nfr, n_grad=ngrad))
        print(f"{cell}: 估计 {theta:6.2f}°  真值 {d:5.1f}°  误差 {e:5.2f}°  "
              f"(帧数 {nfr}, 梯度样本 {ngrad})")

    ok = [r for r in results if np.isfinite(r["err"])]
    good = [r for r in ok if r["err"] <= 5.0]
    print(f"\n汇总：{len(ok)} 格可估，|误差|≤5° 的 {len(good)} 格，"
          f"中位误差 {np.median([r['err'] for r in ok]):.2f}°，最大 {max(r['err'] for r in ok):.2f}°")

    with open(f"{OUT}/rawpoint_grad_results.json", "w") as f:
        json.dump(results, f, indent=1, ensure_ascii=False, default=float)

    # ---- 图 1：估计方向 vs 真值 ----
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import font_manager
    import matplotlib.pyplot as plt
    _REG = {f.name for f in font_manager.fontManager.ttflist}
    for _zh in ("Noto Sans CJK SC", "Noto Sans CJK JP", "WenQuanYi Micro Hei"):
        if _zh in _REG:
            plt.rcParams["font.sans-serif"] = [_zh, "DejaVu Sans"]
            plt.rcParams["axes.unicode_minus"] = False
            break

    fig, ax = plt.subplots(figsize=(7.6, 5.4))
    colors = {"m0": "#888888", "m1": "#d62728", "m2": "#1f77b4"}
    markers = {"c9": "o", "c29": "s"}
    seen = set()
    for r in ok:
        lab = f"{r['mode']}（{r['arm']}）"
        ax.scatter([r["truth"]], [r["theta"]], 70, marker=markers[r["arm"]],
                   color=colors[r["mode"]],
                   label=lab if lab not in seen else None)
        seen.add(lab)
    ax.plot([0, 90], [0, 90], "k--", lw=1, label="理想线")
    ax.set_xticks([5, 45, 90]); ax.set_yticks([0, 15, 30, 45, 60, 75, 90])
    ax.set_xlabel("真值浪向 (°)"); ax.set_ylabel("原始点云梯度估计 (°, mod 180)")
    ax.set_title("原始点云梯度浪向：估计 vs 真值（R2.10 快照，~40 帧/格 ≈400 s）")
    ax.grid(alpha=0.3); ax.legend(fontsize=8)
    fig.tight_layout()
    p1 = os.path.join(OUT, "fig_rawpoint_grad_scatter.png")
    fig.savefig(p1, dpi=125); plt.close(fig)
    print("saved:", p1)

    # ---- 图 2：收敛曲线（m0_d45_c9 与 m0_d90_c9）----
    fig, ax = plt.subplots(figsize=(7.6, 4.6))
    for cell, mode, d, arm in CELLS:
        if (mode, d) not in (("m0", 45.0), ("m0", 90.0), ("m1", 45.0), ("m2", 45.0)):
            continue
        conv = convergence(f"{EV}/{cell}_snaps/snap_*.npz", d)
        if conv:
            ks = [c[0] for c in conv]; es = [c[1] for c in conv]
            ax.plot([k * 10 for k in ks], es, "o-", ms=4,
                    label=f"{mode} d{int(d)} {arm}")
    ax.axhline(5, color="r", ls=":", lw=1, label="5° 参考线")
    ax.set_xscale("log")
    ax.set_xlabel("累积时间 (s)（快照 10 s 间隔）")
    ax.set_ylabel("方向误差 (°)")
    ax.set_title("原始点云梯度浪向：误差随累积时间的收敛")
    ax.grid(alpha=0.3, which="both"); ax.legend(fontsize=8)
    fig.tight_layout()
    p2 = os.path.join(OUT, "fig_rawpoint_grad_convergence.png")
    fig.savefig(p2, dpi=125); plt.close(fig)
    print("saved:", p2)


if __name__ == "__main__":
    main()
