#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.6 lse_spectrum 一体化谱估计分析：方向 + Hm0 + Tp + Tm01。

数据源（wave_eval/r36_*_lse_spectrum.csv / _dir_lse.csv / _lse_calib.csv）：
- lse_spectrum 行尾 8 值 = [dir_deg, sigma_deg, hm0_m, tp_s, tm01_s, rss_norm, n_samples, span_sec]
  （n_samples 为 1 Hz 抽帧后窗内点数 = 帧数×4 点/帧）
- dir_lse 行尾 6 值 = [dir_deg, rss_norm, sigma_deg, n_samples, span_sec, n_freq]
  （n_samples 为原始点计数 ~44 Hz 口径）
- lse_calib 单值 = Hm0_lse / Hm0_4σ_ref（k 交叉校验）

口径：每格取**末端 15 行**（≈150 s 稳态）中位为主指标；另报全行中位对照。
真值：Hs=4/3/2/1/0.5 m、dir=45°、Tp_wind=10.2 s、Tp_swell=20.4 s（双带谱）。

输出：wave_eval/r36_lsespec_metrics.csv + 7 图到报告目录。
"""
import csv
import glob
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import r31_plot_style  # noqa: F401
import matplotlib.pyplot as plt

OUTDIR = "/home/ouc/catkin_ws/wave_eval"
REPDIR = "/home/ouc/catkin_ws/src/docs/report/20261023_round36_lse_spectrum"
os.makedirs(REPDIR, exist_ok=True)

_cands = sorted(glob.glob(os.path.join(OUTDIR, "r36_*_manifest.csv")), key=os.path.getmtime)
assert _cands, "无 r36_*_manifest.csv"
PFX = os.path.basename(_cands[-1])[:-len("_manifest.csv")]

CELLS = ["h40", "h30", "h20", "h10", "h05"]
HS_TRUE = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
DIR_TRUE = 45.0
TP_WIND_TRUE = 10.2
TP_SWELL_TRUE = 20.4


def read_multiarray(path, n_vals):
    """读 Float32MultiArray 展开 CSV，返回 (t_rel_s, vals[N, n_vals])。"""
    ts, rows = [], []
    if not os.path.exists(path):
        return np.array([]), np.zeros((0, n_vals))
    t0 = None
    with open(path) as f:
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < 1 + n_vals:
                continue
            try:
                t = int(p[0])
                v = [float(x) for x in p[-n_vals:]]
            except ValueError:
                continue
            if t0 is None:
                t0 = t
            ts.append((t - t0) / 1e9)
            rows.append(v)
    return np.array(ts), np.array(rows)


def med(a):
    a = np.asarray(a, dtype=np.float64)
    a = a[a == a]
    return float(np.median(a)) if a.size else float("nan")


def main():
    mrows = []
    figs = {}

    # ---------- 逐格提取 ----------
    per = {}
    for c in CELLS:
        t6, v6 = read_multiarray(os.path.join(OUTDIR, "%s_%s_lse_spectrum.csv" % (PFX, c)), 8)
        td, vd = read_multiarray(os.path.join(OUTDIR, "%s_%s_dir_lse.csv" % (PFX, c)), 6)
        tk, vk = read_multiarray(os.path.join(OUTDIR, "%s_%s_lse_calib.csv" % (PFX, c)), 1)
        # 末端 15 行稳态
        tail = v6[-15:] if v6.shape[0] else v6
        th_med = med(tail[:, 0]); sg_med = med(tail[:, 1])
        hm_med = med(tail[:, 2]); tp_med = med(tail[:, 3]); tm_med = med(tail[:, 4])
        rss_med = med(tail[:, 5]); span_med = med(tail[:, 7])
        dt_med = med(vd[-10:, 0]) if vd.shape[0] else float("nan")
        dsig_med = med(vd[-10:, 2]) if vd.shape[0] else float("nan")
        k_med = med(vk[:, 0]) if vk.size else float("nan")
        per[c] = dict(t6=t6, v6=v6, td=td, vd=vd, tk=tk, vk=vk,
                      th=th_med, sg=sg_med, hm=hm_med, tp=tp_med, tm=tm_med,
                      rss=rss_med, span=span_med, dt=dt_med, dsig=dsig_med, k=k_med)
        mrows.append(dict(
            cell=c, hs_true=HS_TRUE[c],
            theta_deg=th_med, theta_err_deg=th_med - DIR_TRUE if th_med == th_med else float("nan"),
            sigma_deg=sg_med, hm0_m=hm_med,
            hm0_err_pct=(hm_med / HS_TRUE[c] - 1) * 100 if hm_med == hm_med else float("nan"),
            tp_s=tp_med, tm01_s=tm_med, rss_norm=rss_med, span_sec=span_med,
            dirlse_theta_deg=dt_med, dirlse_sigma_deg=dsig_med,
            k_med=k_med, n_rows=v6.shape[0], n_dir_rows=vd.shape[0]))

    # ---------- 指标 CSV ----------
    with open(os.path.join(OUTDIR, "r36_lsespec_metrics.csv"), "w") as f:
        w = csv.DictWriter(f, fieldnames=list(mrows[0].keys()))
        w.writeheader()
        for r in mrows:
            w.writerow(r)
    print("== R3.6 lse_spectrum 末端15行稳态口径 ==")
    for r in mrows:
        print("%-4s θ=%6.2f(%+5.2f°) σ=%5.2f  Hm0=%5.2f(%+6.1f%%)  Tp=%6.2f  Tm01=%5.2f  rss=%.2e  dir_lseθ=%6.2f  k=%s" % (
            r["cell"], r["theta_deg"], r["theta_err_deg"], r["sigma_deg"],
            r["hm0_m"], r["hm0_err_pct"], r["tp_s"], r["tm01_s"], r["rss_norm"],
            r["dirlse_theta_deg"], ("%.3f" % r["k_med"]) if r["k_med"] == r["k_med"] else "—"))

    # ---------- 图 1：四指标总览 ----------
    fig, axs = plt.subplots(2, 2, figsize=(11, 8))
    x = [HS_TRUE[c] for c in CELLS]
    ye = [per[c]["th"] - DIR_TRUE for c in CELLS]
    axs[0, 0].bar(range(5), ye, color="#c0504d", alpha=0.85)
    axs[0, 0].axhline(0, color="k", lw=0.8)
    axs[0, 0].axhline(0.2, color="g", ls="--", lw=0.8, label="±0.2° 目标")
    axs[0, 0].axhline(-0.2, color="g", ls="--", lw=0.8)
    axs[0, 0].set_xticks(range(5)); axs[0, 0].set_xticklabels(CELLS)
    axs[0, 0].set_ylabel("θ 误差 (°)"); axs[0, 0].set_title("(a) LSE 一体化方向误差")
    axs[0, 0].legend(fontsize=8)
    hm_e = [(per[c]["hm"] / HS_TRUE[c] - 1) * 100 for c in CELLS]
    axs[0, 1].bar(range(5), hm_e, color="#4f81bd", alpha=0.85)
    axs[0, 1].axhline(0, color="k", lw=0.8)
    axs[0, 1].axhline(3, color="g", ls="--", lw=0.8, label="±3% 目标")
    axs[0, 1].axhline(-3, color="g", ls="--", lw=0.8)
    axs[0, 1].set_xticks(range(5)); axs[0, 1].set_xticklabels(CELLS)
    axs[0, 1].set_ylabel("Hm0 误差 (%)"); axs[0, 1].set_title("(b) Hm0 相对误差")
    axs[0, 1].legend(fontsize=8)
    tp = [per[c]["tp"] for c in CELLS]
    axs[1, 0].bar(range(5), tp, color="#9bbb59", alpha=0.85, label="Tp_lse")
    axs[1, 0].axhline(TP_WIND_TRUE, color="b", ls="--", lw=1, label="Tp_wind 真值 10.2 s")
    axs[1, 0].axhline(TP_SWELL_TRUE, color="r", ls="--", lw=1, label="Tp_swell 真值 20.4 s")
    axs[1, 0].set_xticks(range(5)); axs[1, 0].set_xticklabels(CELLS)
    axs[1, 0].set_ylabel("Tp (s)"); axs[1, 0].set_title("(c) 谱峰周期（单值口径）")
    axs[1, 0].legend(fontsize=8)
    tm = [per[c]["tm"] for c in CELLS]
    axs[1, 1].bar(range(5), tm, color="#8064a2", alpha=0.85)
    axs[1, 1].set_xticks(range(5)); axs[1, 1].set_xticklabels(CELLS)
    axs[1, 1].set_ylabel("Tm01 (s)"); axs[1, 1].set_title("(d) 一阶谱矩周期 Tm01")
    fig.suptitle("R3.6 lse_spectrum 一体化谱估计：5 格稳态指标（末端 15 行中位）")
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(os.path.join(REPDIR, "fig_r36_lse_metrics_overview.png"), dpi=130)
    plt.close(fig)

    # ---------- 图 2：Hm0 时序 ----------
    fig, ax = plt.subplots(figsize=(11, 5))
    for c in CELLS:
        t6, v6 = per[c]["t6"], per[c]["v6"]
        if v6.shape[0]:
            ax.plot(t6, v6[:, 2], lw=1.2, label="%s (真值 %.1f m)" % (c, HS_TRUE[c]))
    ax.set_xlabel("格内时间 (s)"); ax.set_ylabel("Hm0 (m)")
    ax.set_title("R3.6 lse_spectrum Hm0 时序（h40 冷启动段可见前 100 s 污染）")
    ax.legend(fontsize=8, ncol=2); ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(REPDIR, "fig_r36_hm0_timeseries.png"), dpi=130)
    plt.close(fig)

    # ---------- 图 3：θ 时序 ----------
    fig, ax = plt.subplots(figsize=(11, 5))
    for c in CELLS:
        t6, v6 = per[c]["t6"], per[c]["v6"]
        if v6.shape[0]:
            ax.plot(t6, v6[:, 0], lw=1.2, label=c)
    ax.axhline(DIR_TRUE, color="k", ls="--", lw=1.2, label="真值 45°")
    ax.set_xlabel("格内时间 (s)"); ax.set_ylabel("θ (°)")
    ax.set_title("R3.6 lse_spectrum 浪向时序（Stage A，1 Hz × 300 s 谱窗联合）")
    ax.legend(fontsize=8, ncol=2); ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(REPDIR, "fig_r36_theta_timeseries.png"), dpi=130)
    plt.close(fig)

    # ---------- 图 4：Tp 时序 + 双带真值 ----------
    fig, ax = plt.subplots(figsize=(11, 5))
    for c in CELLS:
        t6, v6 = per[c]["t6"], per[c]["v6"]
        if v6.shape[0]:
            ax.plot(t6, v6[:, 3], lw=1.2, label=c)
    ax.axhline(TP_WIND_TRUE, color="b", ls="--", lw=1.2, label="Tp_wind 10.2 s")
    ax.axhline(TP_SWELL_TRUE, color="r", ls="--", lw=1.2, label="Tp_swell 20.4 s")
    ax.set_xlabel("格内时间 (s)"); ax.set_ylabel("Tp (s)")
    ax.set_title("R3.6 谱峰周期时序：双带真值对照（带选失败 = 偏离 10.2 s）")
    ax.set_ylim(0, 30)
    ax.legend(fontsize=8, ncol=2); ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(REPDIR, "fig_r36_tp_timeseries.png"), dpi=130)
    plt.close(fig)

    # ---------- 图 5：k 标定时序 ----------
    fig, ax = plt.subplots(figsize=(11, 4.5))
    for c in CELLS:
        tk, vk = per[c]["tk"], per[c]["vk"]
        if vk.size:
            ax.plot(tk, vk[:, 0], lw=1.2, label="%s (中位 %.3f)" % (c, per[c]["k"]))
    ax.axhline(1.0, color="k", ls="--", lw=1.2, label="k=1 理想")
    ax.axhspan(0.9, 1.1, color="g", alpha=0.08, label="±10% 目标带")
    ax.set_xlabel("格内时间 (s)"); ax.set_ylabel("k = Hm0_lse / Hm0_4σ")
    ax.set_title("R3.6 k 交叉校验（lse_spectrum vs 单探针 4σ 水位计；h40/h30 参考未建立）")
    ax.legend(fontsize=8, ncol=2); ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(REPDIR, "fig_r36_calib_k.png"), dpi=130)
    plt.close(fig)

    # ---------- 图 6：独立 dir_lse 对照（R3.5 口径延续） ----------
    fig, axs = plt.subplots(1, 2, figsize=(11, 4))
    for c in CELLS:
        td, vd = per[c]["td"], per[c]["vd"]
        if vd.shape[0]:
            axs[0].plot(td, vd[:, 0], lw=1.1, label=c)
            axs[1].plot(td, vd[:, 2], lw=1.1, label=c)
    axs[0].axhline(DIR_TRUE, color="k", ls="--", lw=1.2, label="真值 45°")
    axs[0].set_title("独立 dir_lse θ（5 Hz × 90 s）"); axs[0].set_ylabel("θ (°)")
    axs[0].set_xlabel("格内时间 (s)")
    axs[1].set_title("独立 dir_lse σ_θ"); axs[1].set_ylabel("σ (°)")
    axs[1].set_xlabel("格内时间 (s)")
    for a in axs:
        a.legend(fontsize=8, ncol=2); a.grid(alpha=0.3)
    fig.suptitle("R3.6 独立 dir_lse 测向（R3.5 算法口径，与 lse_spectrum Stage A 对照）")
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(os.path.join(REPDIR, "fig_r36_dir_lse_vs_spec.png"), dpi=130)
    plt.close(fig)

    # ---------- 图 7：质量分层（前 15 行 vs 末端 15 行） ----------
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2))
    labels = CELLS
    for i, c in enumerate(CELLS):
        v6 = per[c]["v6"]
        head = v6[:15] if v6.shape[0] else v6
        tail = v6[-15:] if v6.shape[0] else v6
        he = (med(head[:, 2]) / HS_TRUE[c] - 1) * 100 if head.shape[0] else float("nan")
        te = (med(tail[:, 2]) / HS_TRUE[c] - 1) * 100 if tail.shape[0] else float("nan")
        axs[0].bar(i - 0.18, he, width=0.34, color="#d99694", label="前 15 行" if i == 0 else None)
        axs[0].bar(i + 0.18, te, width=0.34, color="#4f81bd", label="末端 15 行" if i == 0 else None)
        hh = med(head[:, 0]) - DIR_TRUE if head.shape[0] else float("nan")
        tt = med(tail[:, 0]) - DIR_TRUE if tail.shape[0] else float("nan")
        axs[1].bar(i - 0.18, hh, width=0.34, color="#d99694")
        axs[1].bar(i + 0.18, tt, width=0.34, color="#4f81bd")
    for a, t in zip(axs, ("Hm0 误差 (%)", "θ 误差 (°)")):
        a.set_xticks(range(5)); a.set_xticklabels(labels); a.set_ylabel(t)
        a.axhline(0, color="k", lw=0.8); a.grid(alpha=0.3, axis="y")
    axs[0].legend(fontsize=8)
    fig.suptitle("R3.6 质量分层：窗积累前段 vs 末端（h40 冷启动污染可辨识）")
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(os.path.join(REPDIR, "fig_r36_quality_layers.png"), dpi=130)
    plt.close(fig)

    print("图与指标完成 -> %s" % REPDIR)


if __name__ == "__main__":
    main()
