#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.2 补充可视化：8 张直观图（净伤害主曲线/谱形/探针死亡时序/热力图/浪向时序等）。"""
import csv
import math
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import r31_plot_style  # noqa: F401  中文字体样式（须在 pyplot 之前）
import matplotlib.pyplot as plt

import glob as _g
_cands = sorted(_g.glob(os.path.join(OUTDIR if "OUTDIR" in dir() else "/home/ouc/catkin_ws/wave_eval", "r34_*_manifest.csv")), key=os.path.getmtime)
assert _cands, "无 r34_*_manifest.csv"
PFX = os.path.basename(_cands[-1])[:-len("_manifest.csv")]

OUTDIR = "/home/ouc/catkin_ws/wave_eval"
REPDIR = "/home/ouc/catkin_ws/src/docs/report/20261022_round34_hssweep_probe1"
WIN_LO, WIN_HI = 330.0, 620.0
CELLS = ["h40", "h30", "h20", "h10", "h05"]
C = {"A": "tab:blue", "B": "tab:red", "C": "tab:green", "base": "k"}


def arm_of(c):
    return "base" if c == "m0" else ("A" if c.startswith("rn") else ("B" if c.startswith("wm") else "C"))


def save(fig, name):
    fig.tight_layout()
    fig.savefig(os.path.join(REPDIR, name), dpi=140)
    plt.close(fig)
    print("saved", name)


def echo_rows(path, ntail):
    out, t0 = [], None
    with open(path) as f:
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < ntail:
                continue
            try:
                t = int(p[0])
                tail = [float(x) for x in p[-ntail:]]
            except ValueError:
                continue
            if t0 is None:
                t0 = t
            out.append(((t - t0) / 1e9, *tail))
    return out


# ── 读指标 ──
dose = {}
err = {}
with open(os.path.join(OUTDIR, "r34_dose_metrics.csv"), newline="") as f:
    for r in csv.DictReader(f):
        dose[r["cell"]] = float(r["dose_points"])
        err[r["cell"]] = float(r["err_pct"])
spec = {}
with open(os.path.join(OUTDIR, "r34_spec_metrics.csv"), newline="") as f:
    for r in csv.DictReader(f):
        spec[r["cell"]] = r
m0err = 0.0  # R3.4：无 m0 格，err 已逐格相对真值

# ── 图1：时域 4σ 误差 vs 真值 Hs（R3.4 主曲线；无 m0、无空白数）──
fig, ax = plt.subplots(figsize=(7.5, 4.8))
hs_sorted = sorted(CELLS, key=lambda c: -dose[c])
xs = [dose[c] for c in hs_sorted]
ys = [err[c] for c in hs_sorted]
ax.plot(xs, ys, "k-o", lw=1.6, ms=5, zorder=3)
for c, x, y in zip(hs_sorted, xs, ys):
    if np.isfinite(y):
        ax.annotate(c, (x, y), fontsize=7.5, xytext=(4, 4), textcoords="offset points")
ax.axhline(0, color="seagreen", ls="--", lw=1, label="真值")
ax.axhline(-10, color="orange", ls="--", lw=1, label="−10% 参考线")
ax.set_xlabel("真值 Hs (m)")
ax.set_ylabel("时域 4σ 误差 %")
ax.set_title("R3.4 主曲线：时域 4σ 误差 vs 海况（2×2 视场/单探针）")
ax.invert_xaxis()
ax.grid(alpha=0.3)
ax.legend(fontsize=8)
save(fig, "fig_r34_net_hurt_vs_count.png")

# ── 图2：四口径误差折线 vs Hs（同一坐标对比）──
fig, ax = plt.subplots(figsize=(7.5, 4.8))
_err4 = {}
with open(os.path.join(OUTDIR, "r34_four_hs_metrics.csv"), newline="") as f:
    for r in csv.DictReader(f):
        _err4[r["cell"]] = r
HS_T = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
for key, lab, col in (("four_sigma", "时域4σ", "tab:blue"), ("tdsig", "时域SIG", "tab:cyan"),
                      ("spec_hm0", "集合谱Hm0", "tab:green"), ("zc_h13", "ZC H1/3", "tab:red")):
    pts_x, pts_y = [], []
    for c in hs_sorted:
        try:
            v = float(_err4[c][key])
        except (KeyError, ValueError):
            continue
        if np.isfinite(v):
            pts_x.append(dose[c])
            pts_y.append((v - HS_T[c]) / HS_T[c] * 100.0)
    ax.plot(pts_x, pts_y, "-o", color=col, lw=1.4, ms=4, label=lab)
ax.axhline(0, color="k", lw=0.8)
ax.axhline(-10, color="orange", ls="--", lw=1, label="−10% 参考线")
ax.set_xlabel("真值 Hs (m)")
ax.set_ylabel("误差 %")
ax.set_title("R3.4 四口径有义波高误差 vs 海况（同一坐标）")
ax.invert_xaxis()
ax.grid(alpha=0.3)
ax.legend(fontsize=8)
save(fig, "fig_r34_three_arm_dose_response.png")

# ── 图3：分频段中位谱对比（高频先伤直观化）──
COMMON = np.arange(0.03, 0.5001, 0.002)
show = [("h40", "k"), ("h20", "tab:cyan"), ("h05", "tab:red")]
fig, ax = plt.subplots(figsize=(8, 4.8))
for cell, col in show:
    stack, t0 = [], None
    with open(os.path.join(OUTDIR, "%s_%s_probe_grid_spectrum.csv" % (PFX, cell))) as f:
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < 10:
                continue
            try:
                t = int(p[0])
                nums = [float(x) for x in p[9:]]
            except ValueError:
                continue
            if t0 is None:
                t0 = t
            if not (WIN_LO <= (t - t0) / 1e9 <= WIN_HI):
                continue
            nf = len(nums) // 2
            fr = np.asarray(nums[:nf])
            S = np.asarray(nums[nf:2 * nf])
            if len(fr) > 10 and fr[-1] >= COMMON[-1]:
                stack.append(np.interp(COMMON, fr, S))
    if stack:
        S_med = np.median(np.stack(stack), axis=0)
        ax.semilogy(COMMON, S_med, color=col, lw=1.3, label="%s（%d 点）" % (cell, dose[cell]))
ax.axvspan(0.035, 0.070, color="purple", alpha=0.08, label="涌浪带")
ax.axvspan(0.070, 0.30, color="green", alpha=0.06, label="风浪带")
ax.set_xlabel("频率 (Hz)")
ax.set_ylabel("S(f) (m²s)")
ax.set_title("窗内中位谱对比：空白加深 → 风浪带（高频）先塌")
ax.grid(alpha=0.3, which="both")
ax.legend(fontsize=8)
save(fig, "fig_r34_median_spectra.png")

# ── 图4：探针存活时序（深档 vs m0）──
fig, ax = plt.subplots(figsize=(8.5, 4.5))
for cell, col in (("h40", "k"), ("h20", "tab:orange"), ("h05", "tab:red")):
    rows = echo_rows(os.path.join(OUTDIR, "%s_%s_probe_grid.csv" % (PFX, cell)), 5)
    ts = [t for t, *_ in rows]
    vs = [r[-2] for r in rows]  # n_probes_used = 倒数第2
    ax.plot(ts, vs, lw=1.0, color=col, label=cell, alpha=0.85)
ax.axvspan(WIN_LO, WIN_HI, color="gray", alpha=0.08, label="测量窗")
ax.set_xlabel("相对时间 (s)")
ax.set_ylabel("存活探针数 / 9")
ax.set_ylim(0, 9.6)
ax.set_title("探针存活时序：深档瞬态饿死（mix24/mix44 一度 1/9），中位数掩盖")
ax.grid(alpha=0.3)
ax.legend(fontsize=8, ncol=5)
save(fig, "fig_r34_probe_alive_timeseries.png")

# ── 图5：格 × 指标绝对误差热力图 ──
metrics = [
    ("Hs_ts 总", {c: abs(err[c]) for c in CELLS}),
    ("Hs_wind", {c: abs(float(spec[c]["hs_wind"]) / 3.2238 * 100 - 100) for c in CELLS}),
    ("Hs_swell", {c: abs(float(spec[c]["hs_swell"]) / 2.3657 * 100 - 100) for c in CELLS}),
    ("Tm_zc", {c: abs(float(spec[c]["tm_zc_err_pct"])) for c in CELLS}),
    ("Tm01", {c: abs(float(spec[c]["tm01_err_pct"])) for c in CELLS}),
    ("Tp_wind", {c: abs(1.0 / float(spec[c]["tp_wind"]) - 1.0 / 10.2) * 100 if float(spec[c]["tp_wind"]) > 0 else np.nan for c in CELLS}),
    ("Tp_swell", {c: abs(1.0 / float(spec[c]["tp_swell"]) - 1.0 / 20.4) * 100 if float(spec[c]["tp_swell"]) > 0 else np.nan for c in CELLS}),
    ("浪向(°)", {c: abs(float(spec[c]["grad_dir"]) - 45.0) for c in CELLS}),
]
M = np.array([[m[1][c] for m in metrics] for c in CELLS])
fig, ax = plt.subplots(figsize=(9, 6.5))
im = ax.imshow(M, cmap="YlOrRd", aspect="auto", vmin=0, vmax=50)
ax.set_xticks(range(len(metrics)))
ax.set_xticklabels([m[0] for m in metrics], rotation=20, ha="right", fontsize=9)
ax.set_yticks(range(len(CELLS)))
ax.set_yticklabels(CELLS, fontsize=9)
for i in range(len(CELLS)):
    for j in range(len(metrics)):
        v = M[i, j]
        ax.text(j, i, "%.0f" % v if np.isfinite(v) else "—", ha="center", va="center",
                fontsize=8, color="k" if v < 32 else "w")
ax.set_title("格 × 指标 绝对误差% 热力图（浪向为 °；含 m0 基线 −22pt）")
fig.colorbar(im, ax=ax, shrink=0.8, label="|误差|%")
save(fig, "fig_r34_heatmap_errors.png")

# ── 图6：浪向时序对比（h40 高海况 vs h05 低海况；真值 45°）──
fig, axes = plt.subplots(2, 1, figsize=(8.5, 5.5), sharex=True, sharey=True)
for ax, cell, col in ((axes[0], "h40", "k"), (axes[1], "h05", "tab:blue")):
    rows = echo_rows(os.path.join(OUTDIR, "%s_%s_grad_dir.csv" % (PFX, cell)), 4)
    ts = [t for t, *_ in rows]
    vs = [r[1] for r in rows]
    ax.plot(ts, vs, lw=0.9, color=col)
    ax.axhline(45, color="seagreen", ls="--", lw=1, label="真值 45°")
    ax.axvspan(WIN_LO, WIN_HI, color="gray", alpha=0.08)
    ax.set_ylabel("grad_dir (°)")
    ax.set_title("%s（4 点帧下梯度浪向，置信度低）" % cell, fontsize=10)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="upper right")
axes[1].set_xlabel("相对时间 (s)")
save(fig, "fig_r34_graddir_timeseries.png")

# ── 图7：Hs_ts 时间序列（m0/rn2/rn4/rn8）──
fig, ax = plt.subplots(figsize=(8.5, 4.5))
for cell, col in (("h40", "k"), ("h20", "tab:cyan"), ("h05", "tab:blue")):
    ts, vs = [], []
    with open(os.path.join(OUTDIR, "%s_%s_series.csv" % (PFX, cell)), newline="") as f:
        t0 = None
        for x in csv.DictReader(f):
            try:
                t = float(x["t_sec"])
                v = float(x["hs_4sigma_ts_m"])
            except (ValueError, KeyError):
                continue
            if t0 is None:
                t0 = t
            ts.append(t - t0)
            vs.append(v)
    ax.plot(ts, vs, lw=0.7, color=col, alpha=0.8, label="%s（中位 %.2f）" % (cell, float(np.median([v for t, v in zip(ts, vs) if WIN_LO <= t <= WIN_HI]))))
ax.axhline(4.0, color="seagreen", ls="--", lw=1, label="真值 4.0")
ax.axvspan(WIN_LO, WIN_HI, color="gray", alpha=0.08, label="测量窗")
ax.set_xlabel("相对时间 (s)")
ax.set_ylabel("Hs_ts (m)")
ax.set_title("时域 4σ Hs 时间序列：空白加深 → 整体压低（注意 m0 也低于真值，见基线警报）")
ax.grid(alpha=0.3)
ax.legend(fontsize=8, ncol=5, loc="lower left")
save(fig, "fig_r34_hs_ts_timeseries.png")

# ── 图8：指标鲁棒性排名（深档三格平均绝对误差条形图）──
deep = ["h20", "h10", "h05"]
names = [m[0] for m in metrics]
avg = [float(np.mean([m[1][c] for c in deep])) for m in metrics]
o = np.argsort(avg)
fig, ax = plt.subplots(figsize=(7.5, 4.2))
ax.barh([names[i] for i in o], [avg[i] for i in o],
        color=["tab:green" if avg[i] < 10 else ("tab:orange" if avg[i] < 25 else "tab:red") for i in o])
for i, v in enumerate(avg):
    ax.text(v + 0.4, i, "%.1f" % v, va="center", fontsize=8)
ax.set_xlabel("深饥饿档（rn8/mix42/mix44）平均 |误差|%")
ax.set_title("指标鲁棒性排名：Tp_swell/Tm01 最稳，Tm_zc/总Hs_ts 最伤")
ax.grid(alpha=0.3, axis="x")
save(fig, "fig_r34_robustness_ranking.png")

print("8 张补充图完成")
