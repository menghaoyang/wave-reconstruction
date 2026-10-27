#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.5：dir_lse 分析——λ_g 依赖曲线 + 三口径对照（新增两图）。"""
import csv, glob, math, os, statistics, sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import r31_plot_style  # noqa: F401  中文字体

import matplotlib.pyplot as plt

OUT = "/home/ouc/catkin_ws/wave_eval"
REPDIR = "/home/ouc/catkin_ws/src/docs/report/20261022_round35_dir_lse"
PFX = os.path.basename(sorted(glob.glob(os.path.join(OUT, "r35_*_manifest.csv")),
                             key=os.path.getmtime)[-1])[:-len("_manifest.csv")]
CELLS = ["h40", "h30", "h20", "h10", "h05"]
HS = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
WIN_LO, WIN_HI = 330.0, 620.0


def read_dir_lse(cell):
    """读 dir_lse.csv，返回窗内 [dir, rss, sigma, n] 中位。"""
    p = os.path.join(OUT, "%s_%s_dir_lse.csv" % (PFX, cell))
    if not os.path.exists(p):
        return None
    ds, rs, ss, ns, t0 = [], [], [], [], None
    with open(p, newline="") as f:
        rd = csv.reader(f)
        next(rd, None)
        for row in rd:
            if len(row) < 8:
                continue
            try:
                t_ns = int(row[0])
                tail = [float(x) for x in row[-6:]]
            except (ValueError, IndexError):
                continue
            if t0 is None:
                t0 = t_ns
            t = (t_ns - t0) / 1e9
            if WIN_LO <= t <= WIN_HI:
                ds.append(tail[0]); rs.append(tail[1])
                ss.append(tail[2]); ns.append(tail[3])
    if not ds:
        return None
    return dict(dir_med=statistics.median(ds), rss_med=statistics.median(rs),
                sigma_med=statistics.median(ss), n_med=statistics.median(ns),
                n_rows=len(ds))


# 能量周期（R3.4/R3.5 实测 Tm01 近似作为 Tp 代表）→ 深水波长
TP_ENERGY = {}
with open(os.path.join(OUT, "r35_spec_metrics.csv"), newline="") as f:
    for r in csv.DictReader(f):
        try:
            TP_ENERGY[r["cell"]] = float(r["tm01"])
        except (KeyError, ValueError):
            pass

res = {}
for c in CELLS:
    d = read_dir_lse(c)
    if d:
        res[c] = d

print("%-4s %5s %7s %8s %9s %8s %9s %6s" % (
    "cell", "Hs", "Tm01", "λ_g m", "相位差°", "θ̂°", "σ_θ°", "|Δθ|°"))
rows = []
for c in CELLS:
    if c not in res:
        continue
    tp = TP_ENERGY.get(c, float("nan"))
    lam = 1.56 * tp * tp
    phase = 360.0 * 2.0 / lam
    dm = res[c]["dir_med"]
    dd = min(abs(dm - 45.0), abs(dm - 45.0 + 180.0), abs(dm - 45.0 - 180.0))
    rows.append(dict(cell=c, hs=HS[c], tp=tp, lam=lam, phase=phase,
                     dir=dm, sigma=res[c]["sigma_med"], ddir=dd,
                     rss=res[c]["rss_med"]))
    print("%-4s %5.1f %7.2f %8.1f %9.2f %8.3f %9.3f %6.3f" % (
        c, HS[c], tp, lam, phase, dm, res[c]["sigma_med"], dd))

with open(os.path.join(OUT, "r35_dir_lse_metrics.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=["cell", "hs", "tm01_s", "lambda_g_m",
                                      "phase_in_aperture_deg", "dir_med_deg",
                                      "sigma_deg", "abs_ddir_deg", "rss_norm"])
    w.writeheader()
    for r in rows:
        w.writerow({"cell": r["cell"], "hs": r["hs"], "tm01_s": r["tp"],
                    "lambda_g_m": r["lam"], "phase_in_aperture_deg": r["phase"],
                    "dir_med_deg": r["dir"], "sigma_deg": r["sigma"],
                    "abs_ddir_deg": r["ddir"], "rss_norm": r["rss"]})

os.makedirs(REPDIR, exist_ok=True)

# ── 图 A：λ_g 依赖（双纵轴：|Δθ| 与 σ_θ vs 域内相位差）──
fig, ax = plt.subplots(figsize=(7.6, 4.8))
ph = [r["phase"] for r in rows]
ax.semilogy(ph, [max(r["ddir"], 1e-4) for r in rows], "o-", color="tab:blue",
            lw=1.5, ms=6, label="|Δθ|（实测误差）")
ax.set_xlabel("域内相位差 2πL/λ_g （L = 2 m） [°]")
ax.set_ylabel("|Δθ| [°]（对数）", color="tab:blue")
ax.tick_params(axis="y", labelcolor="tab:blue")
ax.grid(alpha=0.3, which="both")
for r in rows:
    ax.annotate("%s(Hs=%.1f)" % (r["cell"], r["hs"]),
                (r["phase"], max(r["ddir"], 1e-4)), fontsize=7.5,
                xytext=(5, 4), textcoords="offset points")
ax2 = ax.twinx()
ax2.plot(ph, [r["sigma"] for r in rows], "s--", color="tab:red", lw=1.2, ms=5,
         label="σ_θ（子窗 bootstrap）")
ax2.set_ylabel("σ_θ [°]", color="tab:red")
ax2.tick_params(axis="y", labelcolor="tab:red")
ax.set_title("R3.5 dir_lse：方向精度 vs 域内相位差（物理孔径定下限，时间累积定精度）",
             fontsize=10.5)
h1, l1 = ax.get_legend_handles_labels()
h2, l2 = ax2.get_legend_handles_labels()
ax.legend(h1 + h2, l1 + l2, fontsize=8, loc="lower left")
fig.tight_layout()
fig.savefig(os.path.join(REPDIR, "fig_r35_dir_lse_vs_theory.png"), dpi=140)
plt.close(fig)
print("saved fig_r35_dir_lse_vs_theory.png")

# ── 图 B：三口径对照（真值 45° / dir_lse / grad_dir）──
grad = {}
with open(os.path.join(OUT, "r35_spec_metrics.csv"), newline="") as f:
    for r in csv.DictReader(f):
        try:
            grad[r["cell"]] = float(r["grad_dir"])
        except (KeyError, ValueError):
            pass

fig, ax = plt.subplots(figsize=(8.2, 4.6))
x = np.arange(len(CELLS))
ax.axhline(45.0, color="seagreen", ls="--", lw=1.5, label="真值 45°")
lse = [res[c]["dir_med"] if c in res else np.nan for c in CELLS]
gd = [grad.get(c, np.nan) for c in CELLS]
ax.plot(x, lse, "o-", color="tab:blue", lw=1.6, ms=7, label="dir_lse（LSE 联合测向）")
ax.plot(x, gd, "s--", color="tab:orange", lw=1.2, ms=6, label="grad_dir（结构张量，4 点不可信）")
for i, (a, b) in enumerate(zip(lse, gd)):
    if np.isfinite(a):
        ax.annotate("%.2f°" % a, (i, a), fontsize=7.5, color="tab:blue",
                    xytext=(3, -12), textcoords="offset points")
    if np.isfinite(b):
        ax.annotate("%.0f°" % b, (i, b), fontsize=7, color="tab:orange",
                    xytext=(3, 4), textcoords="offset points")
ax.set_xticks(x)
ax.set_xticklabels(["%s\nHs=%.1f" % (c, HS[c]) for c in CELLS], fontsize=8)
ax.set_ylabel("方向 [°]")
ax.set_title("R3.5 三口径对照：dir_lse 全档命中真值，grad_dir 全档失效", fontsize=10.5)
ax.grid(alpha=0.3)
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(os.path.join(REPDIR, "fig_r35_dir_compare.png"), dpi=140)
plt.close(fig)
print("saved fig_r35_dir_compare.png")
