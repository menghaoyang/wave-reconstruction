#!/usr/bin/env python3
"""第2.3轮（性能修复后的十工况连续实验）后处理。

输入：wave_eval/round23_<ts>_*.csv（prefix 见 PREFIX）
输出：out_dir/ 下 4 张图 + seastate_stats.csv/json + perf.json

与第2.1/2.2轮的差异：
  - 一次连续调度（不再是分轮），升海况顺序（0.5m×5向 → 4.0m×5向）
  - 波场 3000 点/帧（原 4500）
  - 稳定窗 SKIP=300s（A 链瘦身后集合谱需 120s 窗 + ZC 窗 300s）
  - 波高含 ZC H1/3（零上跨时域量）与 ZC Hm0（=集合谱 Hm0 × 包络比）两条
  - 额外统计帧率与 B 段耗时（验证性能修复）
"""
import csv
import json
import math
import os
import sys

import numpy as np

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager
import matplotlib.pyplot as plt

_REG = {f.name for f in font_manager.fontManager.ttflist}
for _zh in ("Noto Sans CJK SC", "Noto Sans CJK JP", "WenQuanYi Micro Hei", "AR PL UMing CN"):
    if _zh in _REG:
        plt.rcParams["font.sans-serif"] = [_zh, "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        break

EV = "/home/ouc/catkin_ws/wave_eval"
OUT = "/home/ouc/catkin_ws/src/docs/report/20261013_round23_50m_seastate"
PREFIX = os.environ.get("PREFIX", "round23_20261012_212759")

DUR, TRANS, SKIP = 600.0, 60.0, 300.0
HS_LIST = [0.5] * 5 + [4.0] * 5
DIR_LIST = [5, 45, 90, 135, 175] * 2
N_SEG = 10
CYC = DUR + TRANS


def load_echo(path, nvals):
    """rosbag echo -p 风格：首行 %time+field 名，第 2 行 label，其后数据。"""
    out = []
    if not os.path.exists(path):
        return np.empty((0, 1 + nvals))
    with open(path) as f:
        rows = list(csv.reader(f))
    for r in rows:
        if len(r) < nvals + 4:
            continue
        try:
            t = float(r[0]) / 1e9
            vals = [float(v) for v in r[-nvals:]]
        except ValueError:
            continue
        out.append([t] + vals)
    return np.array(out) if out else np.empty((0, 1 + nvals))


def load_csvlogger(path):
    """CSV logger 风格（有 header，无 label 行）。"""
    if not os.path.exists(path):
        return {}, 0
    with open(path) as f:
        rd = csv.DictReader(f)
        rows = list(rd)
    return rows, len(rows)


def stats_win(arr, lo, hi, t0, col):
    """取 [t0+lo, t0+hi) 窗口内 col 列的有限值。"""
    if arr.size == 0:
        return np.empty(0)
    m = (arr[:, 0] - t0 >= lo) & (arr[:, 0] - t0 < hi)
    v = arr[m, col]
    return v[np.isfinite(v)]


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def main():
    os.makedirs(OUT, exist_ok=True)
    # 时间基准：以 series.csv 首行为实验起点
    scsv = f"{EV}/{PREFIX}_series.csv"
    zrows, nz = load_csvlogger(f"{EV}/{PREFIX}_zc_probe.csv")
    if not os.path.exists(scsv) or not zrows:
        print("缺数据：", scsv, "或 zc_probe.csv")
        return 1
    ser = list(csv.DictReader(open(scsv)))
    t0 = float(ser[0]["t_sec"])
    S = {k: np.array([float(r[k]) if r[k] not in ("", "nan") else np.nan for r in ser]) for k in ser[0].keys()}
    ts = np.array([float(r["t_sec"]) for r in ser]) - t0

    # 逐探针/网格/方向：直接取 zc_probe（含 fused_* 融合值）与 echo 话题
    zt = np.array([float(r["t_sec"]) for r in zrows])
    zt = zt - t0 if zt[0] > 1e9 else zt
    zcol = {k: np.array([float(r[k]) if r.get(k, "") not in ("", "nan") else np.nan for r in zrows]) for k in zrows[0].keys()}

    grid = load_echo(f"{EV}/{PREFIX}_probe_grid.csv", 5)      # t,Hm0,Tp,Tm,n_used,n_total
    pdir = load_echo(f"{EV}/{PREFIX}_probe_dir.csv", 7)       # t,dir,taux,tauy,corrx,corry,bx,by
    gdir = load_echo(f"{EV}/{PREFIX}_grad_dir.csv", 4)        # t,dir0_180,conf,n,win
    sig = load_echo(f"{EV}/{PREFIX}_params_sig.csv", 4)       # t,Hs_sig,A_sig,tide,npts
    gstat = load_echo(f"{EV}/{PREFIX}_grid_stats.csv", 6)     # t,res,fill,mean,area,total,used
    tim = load_echo(f"{EV}/{PREFIX}_timing.csv", 8)           # t,analyze_ms,total_ms,a_fps,t_fps,best,res,used,total

    rows = []
    for k in range(N_SEG):
        lo, hi = k * CYC + SKIP, k * CYC + DUR
        hs_true = HS_LIST[k]
        dir_true = DIR_LIST[k]
        tp_true = 5.1 * math.sqrt(hs_true)
        m = (ts >= lo) & (ts < hi)

        def gv(col_name):
            v = zcol.get(col_name)
            if v is None:
                return float("nan")
            mm = (zt >= lo) & (zt < hi)
            vv = v[mm]
            vv = vv[np.isfinite(vv)]
            return float(np.mean(vv)) if vv.size else float("nan")

        g_hm0 = stats_win(grid, lo, hi, t0, 1)
        g_tp = stats_win(grid, lo, hi, t0, 2)
        g_tm = stats_win(grid, lo, hi, t0, 3)
        g_used = stats_win(grid, lo, hi, t0, 4)
        p_dir = stats_win(pdir, lo, hi, t0, 1)
        g_dir = stats_win(gdir, lo, hi, t0, 1)
        s_hs = stats_win(sig, lo, hi, t0, 1)
        s_tide = stats_win(sig, lo, hi, t0, 3)
        s_npts = stats_win(sig, lo, hi, t0, 4)

        r = {
            "seg": k + 1,
            "label": f"Hs{hs_true:.1f}@{dir_true}deg",
            "hs_true": hs_true, "dir_true": dir_true, "tp_true": tp_true,
            # 波高
            "grid_hm0": float(np.mean(g_hm0)) if g_hm0.size else float("nan"),
            "zc_hm0": gv("fused_hm0_spec_m"),
            "zc_h13": gv("fused_h13_m"),
            "sig_hs": float(np.mean(s_hs)) if s_hs.size else float("nan"),
            # 周期
            "grid_tp": float(np.mean(g_tp)) if g_tp.size else float("nan"),
            "grid_tm": float(np.mean(g_tm)) if g_tm.size else float("nan"),
            "zc_tp_spec": gv("fused_tp_spec_s"),
            "zc_tp_zc": gv("fused_tp_zc_s"),
            # 方向
            "probe_dir": float(np.mean(p_dir)) if p_dir.size else float("nan"),
            "grad_dir": float(np.mean(g_dir)) if g_dir.size else float("nan"),
            # 健康
            "tide": float(np.mean(s_tide)) if s_tide.size else float("nan"),
            "npts": float(np.mean(s_npts)) if s_npts.size else float("nan"),
            "probes_used": float(np.mean(g_used)) if g_used.size else float("nan"),
        }
        for key in ("grid_hm0", "zc_hm0", "zc_h13", "sig_hs"):
            r[key + "_err"] = abs(r[key] - hs_true) / hs_true * 100 if np.isfinite(r[key]) else float("nan")
        r["grid_tp_err"] = r["grid_tp"] - tp_true if np.isfinite(r["grid_tp"]) else float("nan")
        r["zc_tp_err"] = r["zc_tp_spec"] - tp_true if np.isfinite(r["zc_tp_spec"]) else float("nan")
        r["probe_dir_err"] = wrap180(r["probe_dir"] - dir_true) if np.isfinite(r["probe_dir"]) else float("nan")
        r["grad_dir_err"] = wrap180(r["grad_dir"] - (dir_true % 180.0)) if np.isfinite(r["grad_dir"]) else float("nan")
        r["n_samples"] = int(m.sum())
        rows.append(r)

    with open(f"{OUT}/seastate_stats.csv", "w", newline="") as fp:
        w = csv.DictWriter(fp, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    json.dump(rows, open(f"{OUT}/stats.json", "w"), indent=1)

    # ---- 性能统计 ----
    perf = {}
    if tim.size:
        # tim 每帧一条（t, analyze_ms, total_ms,...）；用相邻间隔算帧率，按海况分组
        raw = np.diff(tim[:, 0])
        mid = (tim[:-1, 0] + tim[1:, 0]) / 2.0 - t0
        ok = (raw > 0) & (raw < 60)
        low_mask = (mid < 5 * CYC) & ok
        high_mask = (mid >= 5 * CYC) & ok
        perf["frame_rate_low_hs"] = float(1.0 / np.median(raw[low_mask])) if low_mask.sum() > 3 else None
        perf["frame_rate_high_hs"] = float(1.0 / np.median(raw[high_mask])) if high_mask.sum() > 3 else None
        perf["frame_interval_ms_low"] = float(np.median(raw[low_mask]) * 1000) if low_mask.sum() > 3 else None
        perf["frame_interval_ms_high"] = float(np.median(raw[high_mask]) * 1000) if high_mask.sum() > 3 else None
        perf["analyze_ms_median"] = float(np.median(tim[:, 1]))
        perf["total_ms_median"] = float(np.median(tim[:, 2]))
        perf["n_frames"] = int(tim.shape[0])
    if gstat.size:
        gg = gstat[np.isfinite(gstat[:, 3])]
        if gg.size:
            perf["fill_ratio_median"] = float(np.median(gg[:, 2]))
            perf["mean_count_median"] = float(np.median(gg[:, 3]))
            perf["used_points_median"] = float(np.median(gg[:, 6]))
            perf["total_points_median"] = float(np.median(gg[:, 5]))
    json.dump(perf, open(f"{OUT}/perf.json", "w"), indent=1)

    # ---- 图 1：波高 ----
    fig, ax = plt.subplots(figsize=(13, 5.2))
    total = N_SEG * CYC
    for k in range(N_SEG):
        lo = k * CYC
        ax.hlines(HS_LIST[k], lo, lo + DUR, color="k", lw=2.2)
    ax.plot(ts, S["gen_hs_m"], color="0.6", lw=0.8, ls=":", label="生成端 gen_hs")
    gt = grid[:, 0] - t0 if grid.size else np.array([])
    if grid.size:
        ax.plot(gt, grid[:, 1], color="tab:red", lw=1.0, label="集合谱 Hm0")
    ax.plot(zt, zcol.get("fused_hm0_spec_m", np.array([])), color="tab:blue", lw=1.0, label="ZC Hm0(集合谱×包络)")
    ax.plot(zt, zcol.get("fused_h13_m", np.array([])), color="tab:green", lw=1.0, label="ZC H1/3(零上跨)")
    st = sig[:, 0] - t0 if sig.size else np.array([])
    if sig.size:
        ax.plot(st, sig[:, 1], color="tab:purple", lw=0.9, ls="--", label="SIG Hs")
    for k in range(N_SEG):
        lo = k * CYC
        ax.axvline(lo, color="0.8", lw=0.5, ls="--")
        ax.axvspan(lo + DUR, lo + CYC, color="0.92")
        ax.text(lo + DUR / 2, 4.6, f"{HS_LIST[k]:.1f}m\n{DIR_LIST[k]}°", ha="center", fontsize=7, color="0.35")
    ax.set_xlim(0, total); ax.set_ylim(0, 5.2)
    ax.set_xlabel("t (s)"); ax.set_ylabel("Hs (m)")
    ax.set_title("第2.3轮 波高：真值 vs 集合谱 / ZC(集合谱×包络) / ZC H1/3 / SIG（50×50 m，3000 点/帧）")
    ax.legend(fontsize=8, ncol=3); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(f"{OUT}/r23_hs.png", dpi=130); plt.close(fig)

    # ---- 图 2：周期 ----
    fig, ax = plt.subplots(figsize=(13, 4.4))
    for k in range(N_SEG):
        lo = k * CYC
        ax.hlines(5.1 * math.sqrt(HS_LIST[k]), lo, lo + DUR, color="k", lw=2.0)
    if grid.size:
        ax.plot(gt, grid[:, 2], color="tab:red", lw=1.0, label="集合谱 Tp")
        ax.plot(gt, grid[:, 3], color="tab:brown", lw=0.9, ls="--", label="集合谱 Tm")
    ax.plot(zt, zcol.get("fused_tp_spec_s", np.array([])), color="tab:blue", lw=1.0, label="ZC Tp(谱)")
    ax.plot(zt, zcol.get("fused_tp_zc_s", np.array([])), color="tab:olive", lw=0.9, ls="-.", label="ZC Tp(零上跨×1.15)")
    for k in range(N_SEG):
        lo = k * CYC
        ax.axvline(lo, color="0.8", lw=0.5, ls="--")
        ax.axvspan(lo + DUR, lo + CYC, color="0.92")
    ax.set_xlim(0, total)
    ax.set_xlabel("t (s)"); ax.set_ylabel("T (s)")
    ax.set_title("第2.3轮 周期：真值 5.1√Hs vs 集合谱 / ZC")
    ax.legend(fontsize=8, ncol=3); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(f"{OUT}/r23_tp.png", dpi=130); plt.close(fig)

    # ---- 图 3：波向 ----
    fig, ax = plt.subplots(figsize=(13, 4.2))
    for k in range(N_SEG):
        lo = k * CYC
        ax.hlines(DIR_LIST[k], lo, lo + DUR, color="k", lw=2.0)
    if pdir.size:
        ax.plot(pdir[:, 0] - t0, pdir[:, 1], "o-", ms=2.5, lw=0.9, color="tab:blue", label="探针阵列")
    if gdir.size:
        ax.plot(gdir[:, 0] - t0, gdir[:, 1], "o-", ms=2, lw=0.7, color="tab:gray", alpha=0.75, label="梯度张量(0~180°)")
    for k in range(N_SEG):
        lo = k * CYC
        ax.axvline(lo, color="0.8", lw=0.5, ls="--")
        ax.axvspan(lo + DUR, lo + CYC, color="0.92")
        ax.text(lo + DUR / 2, 190, f"{DIR_LIST[k]}°", ha="center", fontsize=7, color="0.35")
    ax.set_xlim(0, total); ax.set_ylim(-10, 200)
    ax.set_xlabel("t (s)"); ax.set_ylabel("dir (deg)")
    ax.set_title("第2.3轮 浪向：真值 vs 探针阵列 / 梯度张量")
    ax.legend(fontsize=8, ncol=2); ax.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(f"{OUT}/r23_dir.png", dpi=130); plt.close(fig)

    # ---- 图 4：健康与性能 ----
    fig, axes = plt.subplots(3, 1, figsize=(13, 7.4), sharex=True)
    if sig.size:
        axes[0].plot(st, sig[:, 3], color="c", lw=0.9)
    axes[0].set_ylabel("潮位 (m)"); axes[0].set_title("潮位（真值 0）"); axes[0].grid(alpha=0.3)
    if gstat.size:
        axes[1].plot(gstat[:, 0] - t0, gstat[:, 6], color="tab:blue", lw=0.8, label="网格有效点数 used")
        axes[1].plot(gstat[:, 0] - t0, gstat[:, 5], color="0.6", lw=0.6, ls=":", label="总点数 total")
        axes[1].legend(fontsize=7)
    axes[1].set_ylabel("点数（3000 点/帧采样）"); axes[1].set_title("点云/网格点数"); axes[1].grid(alpha=0.3)
    if tim.size:
        axes[2].plot(tim[:, 0] - t0, tim[:, 2], color="0.35", lw=0.6, label="B 段 total_ms")
        axes[2].plot(tim[:, 0] - t0, tim[:, 1], color="tab:orange", lw=0.6, label="analyze_ms")
        axes[2].legend(fontsize=7)
    axes[2].set_ylabel("B 段耗时 (ms)"); axes[2].set_xlabel("t (s)")
    axes[2].set_title("重建节点 B 段单帧耗时（性能修复效果）"); axes[2].grid(alpha=0.3)
    for a in axes:
        for k in range(N_SEG):
            lo = k * CYC
            a.axvline(lo, color="0.8", lw=0.4, ls="--")
            a.axvspan(lo + DUR, lo + CYC, color="0.92")
    fig.tight_layout(); fig.savefig(f"{OUT}/r23_health.png", dpi=130); plt.close(fig)

    # ---- 控制台汇总 ----
    print(f"输出: {OUT}")
    print(f"{'工况':>14s} {'集合谱Hm0':>10s} {'err':>7s} {'ZC Hm0':>9s} {'err':>7s} {'ZC H1/3':>9s} {'err':>7s} {'SIG':>8s} {'err':>7s} | {'Tp_grid':>8s} {'Tp_zc':>7s} | {'dir探针':>8s} {'err':>6s}")
    for r in rows:
        print(f"{r['label']:>14s} {r['grid_hm0']:10.3f} {r['grid_hm0_err']:6.1f}% {r['zc_hm0']:9.3f} {r['zc_hm0_err']:6.1f}% "
              f"{r['zc_h13']:9.3f} {r['zc_h13_err']:6.1f}% {r['sig_hs']:8.3f} {r['sig_hs_err']:6.1f}% | "
              f"{r['grid_tp']:8.2f} {r['zc_tp_spec']:7.2f} | {r['probe_dir']:8.1f} {r['probe_dir_err']:6.1f}")
    print("性能:", json.dumps(perf, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
