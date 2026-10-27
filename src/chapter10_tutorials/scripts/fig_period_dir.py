#!/usr/bin/env python3
"""周期/浪向精度配图（配合 postprocess_period_dir_r28_29_210.py 使用）。"""
import os

import numpy as np
import matplotlib.pyplot as plt

from postprocess_period_dir_r28_29_210 import ROUNDS

OUT_BASE = "/home/ouc/catkin_ws/src/docs/report"
TP1, TP2 = 10.2, 20.4
MODE_COLOR = {"g0": "#888888", "g1": "#d62728", "g2": "#1f77b4",
              "m0": "#888888", "m1": "#d62728", "m2": "#1f77b4", "m3": "#9467bd"}


def _sel(rows, rid, key, val):
    return [r for r in rows if r["round"] == rid and r[key] == val]


def _label(r):
    return f"{r['mode']}\n{int(r['dir'])}°"


def fig_periods(rows, rid):
    cfg = ROUNDS[rid]
    out = os.path.join(cfg["out"], f"{rid.lower().replace('.', '')}_periods.png")
    cells = sorted([r for r in rows if r["round"] == rid], key=lambda r: (r["mode"], r["dir"]))
    n = len(cells)
    fig, axes = plt.subplots(2, 2, figsize=(15, 8.6))
    x = np.arange(n)

    # (0,0) Tm_zc 与 谱 Tm01 成对
    ax = axes[0][0]
    ax.bar(x - 0.2, [c["tm_zc"] for c in cells], 0.4, label="Tm_zc 上跨零点平均周期", color="#1f77b4")
    ax.bar(x + 0.2, [c["spec_tm01"] for c in cells], 0.4, label="集合谱 Tm01（参考）", color="#ff7f0e")
    ax.set_xticks(x); ax.set_xticklabels([_label(c) for c in cells], fontsize=8)
    ax.set_ylabel("周期 (s)"); ax.set_title("上跨零点平均周期 vs 集合谱 Tm01")
    ax.grid(alpha=0.3, axis="y"); ax.legend(fontsize=8)

    # (0,1) Tm_zc 误差%
    ax = axes[0][1]
    errs = [100.0 * (c["tm_zc"] - c["spec_tm01"]) / c["spec_tm01"] for c in cells]
    bars = ax.bar(x, errs, 0.6, color=["#2ca02c" if abs(e) <= 5 else "#d62728" for e in errs])
    ax.axhline(0, color="k", lw=0.8); ax.axhline(5, color="r", ls=":", lw=1); ax.axhline(-5, color="r", ls=":", lw=1)
    ax.set_xticks(x); ax.set_xticklabels([_label(c) for c in cells], fontsize=8)
    ax.set_ylabel("Tm_zc 误差 % (相对集合谱 Tm01)")
    ax.set_title("上跨零点平均周期精度（绿=|误差|≤5%）")
    for b, e in zip(bars, errs):
        ax.text(b.get_x() + b.get_width() / 2, e + (0.6 if e >= 0 else -1.4), f"{e:+.1f}",
                ha="center", fontsize=7)
    ax.grid(alpha=0.3, axis="y")

    # (1,0) Tp 落点散点
    ax = axes[1][0]
    for c in cells:
        ax.scatter(x[list(cells).index(c)], [c["tp_spec"]], 42, marker="o",
                   color=MODE_COLOR.get(c["mode"], "#333"), label="Tp_spec 集合谱峰" if c is cells[0] else None)
        if np.isfinite(c.get("tp_wind", float("nan"))):
            ax.scatter([x[list(cells).index(c)]], [c["tp_wind"]], 26, marker="v",
                       color="#ff7f0e", label="Tp_wind 双峰分离" if c is cells[0] else None)
        if np.isfinite(c.get("tp_swell", float("nan"))):
            ax.scatter([x[list(cells).index(c)]], [c["tp_swell"]], 26, marker="^",
                       color="#2ca02c", label="Tp_swell 双峰分离" if c is cells[0] else None)
    ax.axhline(TP1, color="k", ls="--", lw=1); ax.text(x[-1] + 0.3, TP1, "Tp1=10.2s", fontsize=8, va="center")
    ax.axhline(TP2, color="k", ls="--", lw=1); ax.text(x[-1] + 0.3, TP2, "Tp2=20.4s", fontsize=8, va="center")
    ax.set_xticks(x); ax.set_xticklabels([_label(c) for c in cells], fontsize=8)
    ax.set_ylabel("周期 (s)"); ax.set_title("集合谱谱峰周期与双峰分离落点")
    ax.grid(alpha=0.3, axis="y"); ax.legend(fontsize=7, loc="upper left")

    # (1,1) 集合谱谱矩 Tm01/Tm02
    ax = axes[1][1]
    ax.bar(x - 0.2, [c["spec_tm01"] for c in cells], 0.4, label="Tm01=m0/m1", color="#8c564b")
    ax.bar(x + 0.2, [c["spec_tm02"] for c in cells], 0.4, label="Tm02=√(m0/m2)", color="#c49c94")
    ax.set_xticks(x); ax.set_xticklabels([_label(c) for c in cells], fontsize=8)
    ax.set_ylabel("周期 (s)"); ax.set_title("集合谱平均周期（离线重算谱矩）")
    ax.grid(alpha=0.3, axis="y"); ax.legend(fontsize=8)

    fig.suptitle(f"{rid} 周期精度分析（窗 [330,620]s 中位；名义 Tp1=10.2s Tp2=20.4s）", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(out, dpi=125)
    plt.close(fig)
    print("saved:", out)


def fig_dirs(rows, rid):
    cfg = ROUNDS[rid]
    out = os.path.join(cfg["out"], f"{rid.lower().replace('.', '')}_directions.png")
    cells = sorted([r for r in rows if r["round"] == rid], key=lambda r: (r["mode"], r["dir"]))
    n = len(cells)
    fig, axes = plt.subplots(1, 2, figsize=(15, 4.6))
    x = np.arange(n)
    for ax, key, ttl, col in ((axes[0], "probe_dir_errabs", "探针阵列浪向误差（|中位误差|°，±180 口径）", "#1f77b4"),
                              (axes[1], "grad_dir_err", "时间窗梯度浪向误差（|中位误差|°，0~180 口径）", "#d62728")):
        vals = [c.get(key, float("nan")) for c in cells]
        bars = ax.bar(x, vals, 0.62, color=col)
        for b, v in zip(bars, vals):
            if np.isfinite(v):
                ax.text(b.get_x() + b.get_width() / 2, v + 0.15, f"{v:.1f}", ha="center", fontsize=7)
        ax.axhline(5, color="r", ls=":", lw=1)
        ax.set_xticks(x); ax.set_xticklabels([_label(c) for c in cells], fontsize=8)
        ax.set_ylabel("误差 (°)"); ax.set_title(ttl)
        ax.grid(alpha=0.3, axis="y")
    fig.suptitle(f"{rid} 浪向精度分析（虚线=5°参考）", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(out, dpi=125)
    plt.close(fig)
    print("saved:", out)


def fig_cross(rows, out_png):
    """三轮对比：Tm_zc 误差%、Tp_spec 落点、浪向误差（每轮 45° 格；R2.10 取 c9）。"""
    fig, axes = plt.subplots(1, 3, figsize=(17, 4.8))
    rids = ["R2.8", "R2.9", "R2.10"]
    colors = {"R2.8": "#2ca02c", "R2.9": "#1f77b4", "R2.10": "#d62728"}
    x = np.arange(3)  # m0/m1|m2/m3
    width = 0.26

    # (0) Tm_zc 误差%
    ax = axes[0]
    for ri, rid in enumerate(rids):
        xs, vs = [], []
        for mi, mode in enumerate(("m0", "m1", "m2")):
            rm = [r for r in rows if r["round"] == rid and r["mode"] == mode
                  and "c29" not in r["cell"] and np.isfinite(r["tm_zc"]) and np.isfinite(r["spec_tm01"])]
            if not rm:
                continue
            e = 100.0 * np.mean([(r["tm_zc"] - r["spec_tm01"]) / r["spec_tm01"] for r in rm])
            xs.append(mi + (ri - 1) * width); vs.append(e)
        if xs:
            ax.bar(xs, vs, width * 0.9, label=rid, color=colors[rid], alpha=0.85)
    ax.axhline(0, color="k", lw=0.8); ax.axhline(5, color="r", ls=":", lw=1); ax.axhline(-5, color="r", ls=":", lw=1)
    ax.set_xticks(range(3)); ax.set_xticklabels(["m0 无空白", "m1 随机1Hz", "m2 游走1m/s"])
    ax.set_ylabel("Tm_zc 误差 % (vs 集合谱 Tm01)")
    ax.set_title("上跨零点平均周期精度：三轮对比"); ax.grid(alpha=0.3, axis="y"); ax.legend(fontsize=8)

    # (1) Tp_spec 落点
    ax = axes[1]
    for ri, rid in enumerate(rids):
        rm = [r for r in rows if r["round"] == rid and "c29" not in r["cell"] and r["dir"] == 45.0
              and np.isfinite(r["tp_spec"])]
        xs = [x[0] - 0.3 + ri * 0.13 + (0 if r["mode"] == "m0" else (0.04 if r["mode"] == "m1" else 0.08))
              for r in rm]
        ax.scatter(xs, [r["tp_spec"] for r in rm], 40, color=colors[rid], label=rid, zorder=3)
    ax.axhline(TP1, color="k", ls="--", lw=1); ax.text(2.62, TP1, "Tp1", fontsize=8)
    ax.axhline(TP2, color="k", ls="--", lw=1); ax.text(2.62, TP2, "Tp2", fontsize=8)
    ax.set_xticks(range(3)); ax.set_xticklabels(["m0", "m1", "m2"])
    ax.set_ylabel("Tp_spec (s)"); ax.set_title("集合谱谱峰周期落点（45° 格）")
    ax.grid(alpha=0.3, axis="y"); ax.legend(fontsize=8)

    # (2) 探针阵列浪向误差
    ax = axes[2]
    for ri, rid in enumerate(rids):
        for mi, mode in enumerate(("m0", "m1", "m2")):
            rm = [r for r in rows if r["round"] == rid and r["mode"] == mode
                  and "c29" not in r["cell"] and np.isfinite(r["probe_dir_errabs"])]
            if not rm:
                continue
            e = float(np.mean([r["probe_dir_errabs"] for r in rm]))
            ax.bar(mi + (ri - 1) * width, e, width * 0.9, color=colors[rid], alpha=0.85,
                   label=rid if mi == 0 else None)
    ax.axhline(5, color="r", ls=":", lw=1)
    ax.set_xticks(range(3)); ax.set_xticklabels(["m0", "m1", "m2"])
    ax.set_ylabel("探针阵列浪向 |误差| °")
    ax.set_title("探针阵列浪向精度：三轮对比"); ax.grid(alpha=0.3, axis="y"); ax.legend(fontsize=8)

    fig.suptitle("空白系列跨轮对比：R2.8(本机)/R2.9(A→C)/R2.10(本机延伸场) —— 周期与浪向精度", fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(out_png, dpi=125)
    plt.close(fig)
    print("saved:", out_png)


def make_figs(rows):
    for rid in ROUNDS:
        if any(r["round"] == rid for r in rows):
            fig_periods(rows, rid)
            fig_dirs(rows, rid)
    out = os.path.join(OUT_BASE, "20261018_round29_holes", "fig_cross_round_period_dir.png")
    fig_cross(rows, out)
