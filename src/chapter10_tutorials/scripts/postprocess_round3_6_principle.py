#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.6 lse_spectrum 原理示意图（进展汇报配图）。

图 1 fig_r36_principle_model.png：
  (a) 观测模型：随机撒点探针 + 平面波叠加（单频示意 + 相位差来源）
  (b) Stage A：残差 rss(θ) 一维搜索（粗扫→抛物线→黄金分割）
图 2 fig_r36_principle_norm.png：
  (a) 每仓正交系数 (a_j,b_j) ↔ 幅值/相位 (A_j,φ_j) 几何
  (b) 归一链路对比：probe_grid 经验系数 vs lse 解析 1/U
输出到 src/docs/report/20261023_round36_lse_spectrum/。
"""
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import r31_plot_style  # noqa: F401
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

REPDIR = "/home/ouc/catkin_ws/src/docs/report/20261023_round36_lse_spectrum"
os.makedirs(REPDIR, exist_ok=True)


def panel_model(ax):
    """(a) 观测模型示意。"""
    rng = np.random.RandomState(7)
    # 波面：单频平面波沿 45° 传播
    A, om, k, th = 1.0, 2 * np.pi * 0.1, (2 * np.pi * 0.1) ** 2 / 9.81, np.radians(45)
    x = np.linspace(-1.6, 1.6, 300)
    yy = 0.6
    t = 12.0
    z = A * np.sin(om * t - k * (x * np.cos(th) + yy * np.sin(th)))
    ax.plot(x, z, lw=2.2, color="#2f6f9f", label="波面 η(x, y=0.6, t)")
    # 传播方向箭头
    ax.annotate("", xy=(1.45, 1.75), xytext=(0.85, 1.75),
                arrowprops=dict(arrowstyle="-|>", lw=2, color="#c0504d"))
    ax.text(1.15, 1.92, "传播方向 θ=45°", ha="center", fontsize=10, color="#c0504d")
    # 随机撒点探针（两帧）
    for frm, (dx, dy, mk) in enumerate([(-0.35, 0.12, "o"), (0.42, -0.28, "s")]):
        px = rng.uniform(-1.45, 1.45, 4)
        py = yy + dy + rng.uniform(-0.05, 0.05, 4)
        pz = A * np.sin(om * (t + frm * 0.25) - k * (px * np.cos(th) + py * np.sin(th)))
        ax.scatter(px, pz, s=42, marker=mk, zorder=5,
                   facecolor="#e8a33d" if frm == 0 else "#7f7f7f",
                   edgecolor="k", lw=0.6,
                   label="第 %d 帧撒点（每帧 4 点随机位置）" % (frm + 1) if frm == 0 else None)
    ax.text(-1.5, -2.1, r"$z_i=\sum_j[a_j\cos\varphi_{ij}+b_j\sin\varphi_{ij}]$"
                        "\n" r"$\varphi_{ij}=\omega_j t_i-k_j(x_i\cos\theta+y_i\sin\theta)$"
                        "\n" r"$k_j=\omega_j^2/g$   （未知：$\theta$ 1 个 + $(a_j,b_j)$ $2J$ 个）",
            fontsize=10.5, va="top",
            bbox=dict(boxstyle="round,pad=0.45", fc="#f4f6f8", ec="#9db4c0"))
    ax.set_xlim(-1.7, 1.7); ax.set_ylim(-2.6, 2.3)
    ax.set_xlabel("x (m)"); ax.set_ylabel("波面高 z (m)")
    ax.set_title("(a) 观测模型：单方向多频平面波 + 每帧随机撒点")
    ax.legend(loc="lower right", fontsize=8.5)


def panel_search(ax):
    """(b) Stage A：rss(θ) 一维搜索。"""
    th = np.linspace(20, 70, 400)
    true = 45.0
    rss = 1.0 + 0.9 * np.cos(np.radians(2 * (th - true))) ** 2 * 0.0 \
        + 0.02 * (th - true) ** 2 / 25.0
    coarse = th[::40]
    ax.plot(th, rss, lw=2.2, color="#2f6f9f", label=r"残差 rss(θ)（θ 固定后幅相有闭式解）")
    ax.plot(coarse, rss[::40], "o", ms=6, color="#c0504d", label="① 3° 粗扫")
    th_p = 44.0
    ax.plot([th_p], [np.interp(th_p, th, rss)], "D", ms=8, color="#e8a33d", zorder=5)
    ax.annotate("② 抛物线插值", xy=(th_p, np.interp(th_p, th, rss)),
                xytext=(28.5, 0.75), fontsize=9.5,
                arrowprops=dict(arrowstyle="->", lw=1.2))
    ax.annotate("③ 黄金分割细化（0.1°）", xy=(true, np.interp(true, th, rss)),
                xytext=(48.5, 0.55), fontsize=9.5,
                arrowprops=dict(arrowstyle="->", lw=1.2))
    ax.axvline(true, color="g", ls="--", lw=1.2)
    ax.text(true, 1.28, "真值 45°", ha="center", color="g", fontsize=10)
    ax.set_xlabel("方向 θ (°)"); ax.set_ylabel("加权残差 rss(θ)")
    ax.set_title("(b) Stage A：非线性只留 1 个参数 θ → 一维全局搜索，无初值依赖")
    ax.legend(loc="upper right", fontsize=8.5)
    ax.set_ylim(0.35, 1.45)


def panel_ab(ax):
    """(a) (a_j,b_j) ↔ (A_j,φ_j) 几何。"""
    th_c = np.linspace(0, 2 * np.pi, 200)
    ax.plot(np.cos(th_c), np.sin(th_c), lw=1.2, color="#bbbbbb")
    a, b = 0.62, 0.48
    ax.arrow(0, 0, a, b, width=0.012, head_width=0.07, color="#c0504d", length_includes_head=True)
    ax.plot([a, a], [0, b], ls=":", color="#8064a2", lw=1.4)
    ax.plot([0, a], [b, b], ls=":", color="#8064a2", lw=1.4)
    ax.text(a / 2, -0.12, r"$a_j$（cos 系数）", ha="center", fontsize=10, color="#8064a2")
    ax.text(-0.02, b / 2, r"$b_j$", ha="right", fontsize=10, color="#8064a2")
    ax.annotate(r"$A_j=\sqrt{a_j^2+b_j^2}$（幅值）", xy=(a / 2 + 0.05, b / 2 + 0.03),
                xytext=(0.35, 0.85), fontsize=10.5,
                arrowprops=dict(arrowstyle="->", lw=1.1))
    ax.annotate(r"$\varphi_j=\mathrm{atan2}(b_j,a_j)$（相位）", xy=(0.2, 0.22),
                xytext=(-1.45, 0.72), fontsize=10.5,
                arrowprops=dict(arrowstyle="->", lw=1.1))
    ax.set_aspect("equal")
    ax.set_xlim(-1.25, 1.25); ax.set_ylim(-0.55, 1.25); ax.axis("off")
    ax.set_title("(a) “每仓幅相” = 每频率仓的一对正交系数 (a_j, b_j)\n"
                 "z 对 (a,b) 线性 → LS 闭式解；对 φ 非线性 → 故用正交形式", fontsize=10.5)


def box(ax, xy, w, h, text, fc, ec, fs=9.5):
    ax.add_patch(FancyBboxPatch(xy, w, h, boxstyle="round,pad=0.02",
                                fc=fc, ec=ec, lw=1.3))
    ax.text(xy[0] + w / 2, xy[1] + h / 2, text, ha="center", va="center", fontsize=fs)


def arrow(ax, p, q, color="#555555"):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=14,
                                 color=color, lw=1.4))


def panel_norm(ax):
    """(b) 归一链路对比框图。"""
    ax.set_xlim(0, 10); ax.set_ylim(0, 10); ax.axis("off")
    ax.set_title("(b) 两条链路：为什么 probe_grid 需要经验系数、lse 不需要", fontsize=10.5)
    # 左：probe_grid
    box(ax, (0.25, 8.2), 3.6, 1.2, "点云 z（有偏采样：\n撒点/遮挡/峰谷不均）", "#fbe9e7", "#c0504d")
    box(ax, (0.25, 6.4), 3.6, 1.2, "探针盒 z 时序\n（无物理模型还原波面）", "#fbe9e7", "#c0504d")
    box(ax, (0.25, 4.6), 3.6, 1.2, "FFT 集合谱 S(f)\n量纲失真", "#fbe9e7", "#c0504d")
    box(ax, (0.25, 2.4), 3.6, 1.6, "经验修正系数\n（用已知 Hs/谱型回归；\n绑定几何/点密度/谱型）", "#f6d3d0", "#c0504d", fs=9)
    box(ax, (0.25, 0.5), 3.6, 1.2, "Hm0：−9%~−56%\n条件一变即失配", "#efd5d3", "#aa3333", fs=9.5)
    arrow(ax, (2.05, 8.2), (2.05, 7.6)); arrow(ax, (2.05, 6.4), (2.05, 5.8))
    arrow(ax, (2.05, 4.6), (2.05, 4.0)); arrow(ax, (2.05, 2.4), (2.05, 1.7))
    # 右：lse
    box(ax, (6.1, 8.2), 3.6, 1.2, "点云 z\n（同上有偏）", "#eaf2f8", "#2f6f9f")
    box(ax, (6.1, 6.4), 3.6, 1.2, "参数化波面模型拟合\n（色散 k=ω²/g + 方向 θ）", "#eaf2f8", "#2f6f9f")
    box(ax, (6.1, 4.6), 3.6, 1.2, "窗增益 U 可解析计算\nw ← w/√U", "#eaf2f8", "#2f6f9f")
    box(ax, (6.1, 2.4), 3.6, 1.6, "Parseval：谱积分\n≡ 波面方差（恒等式）", "#dce9f5", "#2f6f9f")
    box(ax, (6.1, 0.5), 3.6, 1.2, "Hm0：+2.9%~+4.7%\n零标定常数", "#d5e6d0", "#4a7c3f", fs=9.5)
    arrow(ax, (7.9, 8.2), (7.9, 7.6)); arrow(ax, (7.9, 6.4), (7.9, 5.8))
    arrow(ax, (7.9, 4.6), (7.9, 4.0)); arrow(ax, (7.9, 2.4), (7.9, 1.7))
    ax.text(5.0, 9.6, "probe_grid 谱（左）｜lse_spectrum（右）", ha="center",
            fontsize=11, fontweight="bold")


def main():
    fig, axs = plt.subplots(1, 2, figsize=(12.5, 4.9))
    panel_model(axs[0]); panel_search(axs[1])
    fig.suptitle("lse_spectrum 原理 I：观测模型与两阶段求解", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    p1 = os.path.join(REPDIR, "fig_r36_principle_model.png")
    fig.savefig(p1, dpi=130); plt.close(fig)

    fig, axs = plt.subplots(1, 2, figsize=(12.5, 5.0))
    panel_ab(axs[0]); panel_norm(axs[1])
    fig.suptitle("lse_spectrum 原理 II：幅相系数几何 与 解析归一 vs 经验系数", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    p2 = os.path.join(REPDIR, "fig_r36_principle_norm.png")
    fig.savefig(p2, dpi=130); plt.close(fig)
    print("saved:", p1)
    print("saved:", p2)


if __name__ == "__main__":
    main()
