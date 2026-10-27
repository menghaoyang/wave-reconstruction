#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.7 结题分析：自适应双带边界 + 分带值发布 的 5 格在线验证。

数据源（r37_*_lse_spectrum.csv 10 字段 = [dir,σ,hm0,tp,tm01,rss,n,span,tp_wind_a,tp_swell_a]）：
- 口径：每格末端 15 行（≈150 s 稳态）中位（R3.6 结论：稳态中位是正确读法）
- 双 Tp 真值（Hs 依赖）：Tp1=5.1√Hs（风浪）、Tp2=2·Tp1（涌浪）
- 成功标准：S2 全档 |e|≤1.5 s；S3 Hm0/θ/Tm01 不回退；S4 k 可算 5/5

输出：wave_eval/r37_lsespec_metrics.csv + 4 图到报告目录 20261023_round37_adaptive_band。
"""
import csv
import glob
import math
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import r31_plot_style  # noqa: F401
import matplotlib.pyplot as plt

OUTDIR = "/home/ouc/catkin_ws/wave_eval"
REPDIR = "/home/ouc/catkin_ws/src/docs/report/20261023_round37_adaptive_band"
os.makedirs(REPDIR, exist_ok=True)
TAIL = 15
CELLS = ["h40", "h30", "h20", "h10", "h05"]
HS_TRUE = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
DIR_TRUE = 45.0

_c = sorted(glob.glob(os.path.join(OUTDIR, "r37_*_manifest.csv")), key=os.path.getmtime)
assert _c, "无 r37_*_manifest.csv"
PFX = os.path.basename(_c[-1])[:-len("_manifest.csv")]


def med(a):
    a = np.asarray(a, dtype=np.float64)
    a = a[a == a]
    return float(np.median(a)) if a.size else float("nan")


def read_ma(path, n_vals):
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


def main():
    rows = []
    per = {}
    for c in CELLS:
        hs = HS_TRUE[c]
        tp1_t = 5.1 * math.sqrt(hs)
        tp2_t = 2.0 * tp1_t
        t6, v6 = read_ma(os.path.join(OUTDIR, "%s_%s_lse_spectrum.csv" % (PFX, c)), 10)
        td, vd = read_ma(os.path.join(OUTDIR, "%s_%s_dir_lse.csv" % (PFX, c)), 6)
        tk, vk = read_ma(os.path.join(OUTDIR, "%s_%s_lse_calib.csv" % (PFX, c)), 1)
        tail = v6[-TAIL:] if v6.shape[0] else v6
        th, sg = med(tail[:, 0]), med(tail[:, 1])
        hm, tp, tm = med(tail[:, 2]), med(tail[:, 3]), med(tail[:, 4])
        rss = med(tail[:, 5])
        tp_wa, tp_sa = med(tail[:, 8]), med(tail[:, 9])
        dt = med(vd[-10:, 0]) if vd.shape[0] else float("nan")
        k = med(vk[:, 0]) if vk.size else float("nan")
        per[c] = dict(t6=t6, v6=v6, tk=tk, vk=vk)
        rows.append(dict(
            cell=c, hs_true=hs, tp1_true=tp1_t, tp2_true=tp2_t,
            theta_deg=th, theta_err=(th - DIR_TRUE) if th == th else float("nan"),
            sigma_deg=sg, hm0_m=hm,
            hm0_err=(hm / hs - 1) * 100 if hm == hm else float("nan"),
            tp_allband=tp, tm01_s=tm, rss_norm=rss,
            tp_wind_a=tp_wa, tp_wind_e=(tp_wa - tp1_t) if tp_wa == tp_wa else float("nan"),
            tp_swell_a=tp_sa, tp_swell_e=(tp_sa - tp2_t) if tp_sa == tp_sa else float("nan"),
            k_med=k, n_rows=v6.shape[0],
            span_med=med(tail[:, 7]) if tail.shape[0] else float("nan")))
    with open(os.path.join(OUTDIR, "r37_lsespec_metrics.csv"), "w") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow(r)

    print("== R3.7 末端 %d 行稳态口径 ==" % TAIL)
    ok_w = ok_s = n = 0
    for r in rows:
        print("%-4s θ=%6.2f(%+5.2f) Hm0=%5.2f(%+6.1f%%) Tm01=%5.2f | "
              "Tp_wd_a=%5.2f(真%5.2f,e%+5.2f) Tp_sw_a=%6.2f(真%5.2f,e%+6.2f) | k=%s rows=%d" % (
                  r["cell"], r["theta_deg"], r["theta_err"], r["hm0_m"], r["hm0_err"],
                  r["tm01_s"], r["tp_wind_a"], r["tp1_true"], r["tp_wind_e"],
                  r["tp_swell_a"], r["tp2_true"], r["tp_swell_e"],
                  ("%.3f" % r["k_med"]) if r["k_med"] == r["k_med"] else "—", r["n_rows"]))
        n += 1
        ok_w += int(r["tp_wind_e"] == r["tp_wind_e"] and abs(r["tp_wind_e"]) <= 1.5)
        ok_s += int(r["tp_swell_e"] == r["tp_swell_e"] and abs(r["tp_swell_e"]) <= 1.5)
    print("-- S2 双 Tp 命中（|e|≤1.5 s）：wind %d/%d, swell %d/%d --" % (ok_w, n, ok_s, n))
    kk = [r["k_med"] for r in rows if r["k_med"] == r["k_med"]]
    print("-- S4 k 可算：%d/%d 格 --" % (len(kk), n))

    # 图 1：双 Tp 命中对照
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2))
    for i, c in enumerate(CELLS):
        r = rows[i]
        axs[0].bar(i - 0.18, r["tp_wind_a"], width=0.34, color="#4f81bd")
        axs[0].bar(i + 0.18, r["tp1_true"], width=0.34, color="#c6d9f0", edgecolor="k", lw=0.5)
        axs[1].bar(i - 0.18, r["tp_swell_a"], width=0.34, color="#9bbb59")
        axs[1].bar(i + 0.18, r["tp2_true"], width=0.34, color="#dfe8d0", edgecolor="k", lw=0.5)
    for a, t, yl in ((axs[0], "(a) Tp_wind 自适应 vs 真值 Tp1", "Tp (s)"),
                     (axs[1], "(b) Tp_swell 自适应 vs 真值 Tp2", "Tp (s)")):
        a.set_xticks(range(5)); a.set_xticklabels(CELLS); a.set_ylabel(yl); a.set_title(t)
        a.grid(alpha=0.3, axis="y")
    axs[0].legend(["tp_wind_a", "Tp1 真值"], fontsize=8)
    axs[1].legend(["tp_swell_a", "Tp2 真值"], fontsize=8)
    fig.suptitle("R3.7 自适应带双 Tp：5 格在线命中（末端 %d 行稳态）" % TAIL)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(os.path.join(REPDIR, "fig_r37_tp_adaptive.png"), dpi=130)
    plt.close(fig)

    # 图 2：Tp 误差条
    fig, ax = plt.subplots(figsize=(8.5, 4.2))
    x = np.arange(5)
    ew = [r["tp_wind_e"] for r in rows]
    es = [r["tp_swell_e"] for r in rows]
    ax.bar(x - 0.18, ew, width=0.34, color="#4f81bd", label="Tp_wind 误差")
    ax.bar(x + 0.18, es, width=0.34, color="#9bbb59", label="Tp_swell 误差")
    ax.axhspan(-1.5, 1.5, color="g", alpha=0.10, label="S2 标准 ±1.5 s")
    ax.axhline(0, color="k", lw=0.8)
    ax.set_xticks(x); ax.set_xticklabels(CELLS); ax.set_ylabel("Tp 误差 (s)")
    ax.set_title("R3.7 双 Tp 误差：自适应带边界")
    ax.legend(fontsize=8); ax.grid(alpha=0.3, axis="y")
    fig.tight_layout()
    fig.savefig(os.path.join(REPDIR, "fig_r37_tp_error.png"), dpi=130)
    plt.close(fig)

    # 图 3：Hm0/θ 时序
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2))
    for c in CELLS:
        t6, v6 = per[c]["t6"], per[c]["v6"]
        if v6.shape[0]:
            axs[0].plot(t6, v6[:, 2], lw=1.1, label=c)
            axs[1].plot(t6, v6[:, 0], lw=1.1, label=c)
    axs[0].set_title("Hm0 时序"); axs[0].set_ylabel("Hm0 (m)")
    axs[1].axhline(DIR_TRUE, color="k", ls="--", lw=1.1, label="真值 45°")
    axs[1].set_title("θ 时序"); axs[1].set_ylabel("θ (°)")
    for a in axs:
        a.set_xlabel("格内时间 (s)"); a.legend(fontsize=8, ncol=2); a.grid(alpha=0.3)
    fig.suptitle("R3.6→R3.7 不回退检查：Hm0 与 θ（S3）")
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(os.path.join(REPDIR, "fig_r37_hm0_theta_ts.png"), dpi=130)
    plt.close(fig)

    # 图 4：k 时序
    fig, ax = plt.subplots(figsize=(9, 4))
    any_k = False
    for c in CELLS:
        tk, vk = per[c]["tk"], per[c]["vk"]
        if vk.size:
            any_k = True
            ax.plot(tk, vk[:, 0], lw=1.1, label="%s (中位 %.3f)" % (c, med(vk[:, 0])))
    ax.axhline(1.0, color="k", ls="--", lw=1.1)
    ax.axhspan(0.9, 1.1, color="g", alpha=0.08)
    ax.set_xlabel("格内时间 (s)"); ax.set_ylabel("k = Hm0_lse / Hm0_4σ")
    ax.set_title("R3.7 k 交叉校验（轮首预热后 h40/h30 应有值，S4）")
    if any_k:
        ax.legend(fontsize=8, ncol=2)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(REPDIR, "fig_r37_calib_k.png"), dpi=130)
    plt.close(fig)
    print("图与指标完成 -> %s" % REPDIR)


if __name__ == "__main__":
    main()
