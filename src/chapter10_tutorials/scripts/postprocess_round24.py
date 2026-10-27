#!/usr/bin/env python3
"""第2.4轮（中等海况十五工况连续实验）后处理。

输入：wave_eval/round24_<ts>_*.csv
输出：out_dir/ 下 6 张图 + seastate_stats.csv/json + pose_stats.json + perf.json

与第2.3轮的差异：
  - 15 段：Hs=1.0×5向 → 2.0×5向 → 3.0×5向（升海况，覆盖中段）
  - 采样 2500 点/帧（原 3000）
  - 新增波致姿态：/wave/rot_angles（roll,pitch,yaw）、/wave/heave
    理论：heave_rms = Hs/4
          pitch_rms = (Hs/4)·k·cosθ
          roll_rms  = (Hs/4)·k·sinθ     其中 k=(2π/Tp)²/g
    → 因 Tp = 5.1√Hs，k∝1/Hs，故 pitch_rms 与 Hs 近似无关；roll_rms 随浪向角正弦变化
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
OUT = os.environ.get("OUT", "/home/ouc/catkin_ws/src/docs/report/20261013_round24_mid_seastate")
PREFIX = os.environ.get("PREFIX", "round24_20261013_020324")

DUR, TRANS, SKIP = 600.0, 60.0, 300.0
HS_LIST = [1.0] * 5 + [2.0] * 5 + [3.0] * 5
DIR_LIST = [5, 45, 90, 135, 175] * 3
N_SEG = 15
CYC = DUR + TRANS
G = 9.81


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
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return list(csv.DictReader(f))


def stats_win(arr, lo, hi, t0, col):
    if arr.size == 0:
        return np.empty(0)
    m = (arr[:, 0] - t0 >= lo) & (arr[:, 0] - t0 < hi)
    v = arr[m, col]
    return v[np.isfinite(v)]


def wrap180(d):
    return (d + 180.0) % 360.0 - 180.0


def equal_energy_freqs(tp, n=10):
    """JONSWAP(γ=3.3) 等能量离散：按累积能量等分取 N 个代表频率。"""
    fp = 1.0 / tp
    f = np.linspace(1e-4, 20.0, 200000)
    sig = np.where(f <= fp, 0.07, 0.09)
    r = np.exp(-((f - fp) ** 2) / (2.0 * sig ** 2 * fp ** 2))
    s = f ** -5 * np.exp(-1.25 * (fp / f) ** 4) * 3.3 ** r
    cdf = np.cumsum(s)
    cdf /= cdf[-1]
    return np.interp((np.arange(n) + 0.5) / n, cdf, f)


def effective_wavenumber(tp, n=10):
    """波面斜率由谱的高阶矩决定，等效波数 k_eff = sqrt(mean(k_i^2))。

    对 N=10 等能量离散的 JONSWAP，k_eff/k_p ≈ 1.747（与 Hs 无关）。
    谱峰近似 k_p 只适用于窄带（单一波数）情形，会低估斜率约 43%。
    """
    kp = (2.0 * math.pi / tp) ** 2 / G
    fi = equal_energy_freqs(tp, n)
    ki = (2.0 * math.pi * fi) ** 2 / G
    return float(np.sqrt(np.mean(ki ** 2))), kp


def main():
    os.makedirs(OUT, exist_ok=True)
    scsv = f"{EV}/{PREFIX}_series.csv"
    zrows = load_csvlogger(f"{EV}/{PREFIX}_zc_probe.csv")
    if not os.path.exists(scsv) or not zrows:
        print("缺数据：", scsv)
        return 1
    ser = load_csvlogger(scsv)
    t0 = float(ser[0]["t_sec"])
    S = {k: np.array([float(r[k]) if r[k] not in ("", "nan") else np.nan for r in ser]) for k in ser[0].keys()}
    ts = np.array([float(r["t_sec"]) for r in ser]) - t0

    zt = np.array([float(r["t_sec"]) for r in zrows])
    # zc_probe.csv 写的是绝对时间，需与 series.csv 的 t0 对齐
    if zt.size and zt[0] > 1e9:
        zt = zt - t0
    zcol = {k: np.array([float(r[k]) if r.get(k, "") not in ("", "nan") else np.nan for r in zrows]) for k in zrows[0].keys()}

    grid = load_echo(f"{EV}/{PREFIX}_probe_grid.csv", 5)     # t,Hm0,Tp_spec,Tm_zc,n_used,n_total
    pdir = load_echo(f"{EV}/{PREFIX}_probe_dir.csv", 7)      # t,dir,taux,tauy,corrx,corry,bx,by
    gdir = load_echo(f"{EV}/{PREFIX}_grad_dir.csv", 4)       # t,dir0_180,conf,n,win
    sig = load_echo(f"{EV}/{PREFIX}_params_sig.csv", 4)      # t,Hs_sig,A_sig,tide,npts
    gstat = load_echo(f"{EV}/{PREFIX}_grid_stats.csv", 6)    # t,res,fill,mean,area,total,used
    tim = load_echo(f"{EV}/{PREFIX}_timing.csv", 8)          # t,analyze,total,...
    rot = load_echo(f"{EV}/{PREFIX}_rot_angles.csv", 3)      # t,roll,pitch,yaw
    hev = load_echo(f"{EV}/{PREFIX}_heave.csv", 1)           # t,heave

    # 实验后期生成端进入 final 状态空转（进程未自动退出），仅保留前 15 段有效数据
    T_END = N_SEG * CYC

    def clip2(a):
        return a[(a[:, 0] - t0) < T_END] if a.size else a

    grid, pdir, gdir, sig, gstat, tim, rot, hev = map(
        clip2, (grid, pdir, gdir, sig, gstat, tim, rot, hev))
    m_ser = ts < T_END
    ts = ts[m_ser]
    for _k in S:
        S[_k] = S[_k][m_ser]
    m_zc = zt < T_END
    zt = zt[m_zc]
    for _k in zcol:
        zcol[_k] = zcol[_k][m_zc]

    rows, pose_rows = [], []
    for k in range(N_SEG):
        lo, hi = k * CYC + SKIP, k * CYC + DUR
        hs_true, dir_true = HS_LIST[k], DIR_LIST[k]
        tp_true = 5.1 * math.sqrt(hs_true)
        k_wave = (2.0 * math.pi / tp_true) ** 2 / G
        k_eff, _kp = effective_wavenumber(tp_true)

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

        # 姿态统计（去均值后的标准差 = 波致分量）
        r_roll = stats_win(rot, lo, hi, t0, 1)
        r_pitch = stats_win(rot, lo, hi, t0, 2)
        h_hev = stats_win(hev, lo, hi, t0, 1)

        def rms(v):
            return float(np.sqrt(np.mean((v - np.mean(v)) ** 2))) if v.size > 3 else float("nan")

        r = {
            "seg": k + 1,
            "label": f"Hs{hs_true:.1f}@{dir_true}deg",
            "hs_true": hs_true, "dir_true": dir_true, "tp_true": tp_true,
            "k_wave": k_wave,
            "grid_hm0": float(np.mean(g_hm0)) if g_hm0.size else float("nan"),
            "zc_hm0": gv("fused_hm0_spec_m"),
            "zc_h13": gv("fused_h13_m"),
            "sig_hs": float(np.mean(s_hs)) if s_hs.size else float("nan"),
            "grid_tp": float(np.mean(g_tp)) if g_tp.size else float("nan"),
            "grid_tm": float(np.mean(g_tm)) if g_tm.size else float("nan"),
            "zc_tp_spec": gv("fused_tp_spec_s"),
            "zc_tp_zc": gv("fused_tp_zc_s"),
            "probe_dir": float(np.mean(p_dir)) if p_dir.size else float("nan"),
            "grad_dir": float(np.mean(g_dir)) if g_dir.size else float("nan"),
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
        r["n_samples"] = int(((ts >= lo) & (ts < hi)).sum())
        rows.append(r)

        # 姿态：测量 rms vs 理论 rms
        pr = {
            "seg": k + 1, "label": r["label"], "hs_true": hs_true, "dir_true": dir_true,
            "roll_rms_deg": rms(r_roll), "pitch_rms_deg": rms(r_pitch), "heave_rms_m": rms(h_hev),
            "roll_mean_deg": float(np.mean(r_roll)) if r_roll.size else float("nan"),
            "pitch_mean_deg": float(np.mean(r_pitch)) if r_pitch.size else float("nan"),
            "heave_mean_m": float(np.mean(h_hev)) if h_hev.size else float("nan"),
            # 理论：heave = η（由 m0 决定）；pitch/roll 由波面斜率决定，
            # 斜率的标准差由谱高阶矩给出，用等效波数 k_eff（非谱峰 k_p）
            "heave_rms_th": hs_true / 4.0,
            "pitch_rms_th_deg": math.degrees((hs_true / 4.0) * k_eff * abs(math.cos(math.radians(dir_true)))),
            "roll_rms_th_deg": math.degrees((hs_true / 4.0) * k_eff * abs(math.sin(math.radians(dir_true)))),
            "pitch_rms_peak_deg": math.degrees((hs_true / 4.0) * k_wave * abs(math.cos(math.radians(dir_true)))),
            "roll_rms_peak_deg": math.degrees((hs_true / 4.0) * k_wave * abs(math.sin(math.radians(dir_true)))),
            "k_eff_over_kp": k_eff / k_wave if k_wave else float("nan"),
            "n_pose": int(r_roll.size),
        }
        pr["heave_rel_err_pct"] = (pr["heave_rms_m"] - pr["heave_rms_th"]) / pr["heave_rms_th"] * 100 \
            if np.isfinite(pr["heave_rms_m"]) else float("nan")
        pr["pitch_rel_err_pct"] = (pr["pitch_rms_deg"] - pr["pitch_rms_th_deg"]) / pr["pitch_rms_th_deg"] * 100 \
            if np.isfinite(pr["pitch_rms_deg"]) and pr["pitch_rms_th_deg"] > 1e-6 else float("nan")
        pr["roll_rel_err_pct"] = (pr["roll_rms_deg"] - pr["roll_rms_th_deg"]) / pr["roll_rms_th_deg"] * 100 \
            if np.isfinite(pr["roll_rms_deg"]) and pr["roll_rms_th_deg"] > 1e-6 else float("nan")
        pose_rows.append(pr)

    with open(f"{OUT}/seastate_stats.csv", "w", newline="") as fp:
        w = csv.DictWriter(fp, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    json.dump(rows, open(f"{OUT}/stats.json", "w"), indent=1)
    with open(f"{OUT}/pose_stats.csv", "w", newline="") as fp:
        w = csv.DictWriter(fp, fieldnames=list(pose_rows[0].keys()))
        w.writeheader(); w.writerows(pose_rows)
    json.dump(pose_rows, open(f"{OUT}/pose_stats.json", "w"), indent=1)

    # ---- 性能统计 ----
    perf = {}
    if tim.size:
        raw = np.diff(tim[:, 0])
        mid = (tim[:-1, 0] + tim[1:, 0]) / 2.0 - t0
        ok = (raw > 0) & (raw < 60)
        for lo_i, hi_i, tag in ((0, 5, "hs1.0"), (5, 10, "hs2.0"), (10, 15, "hs3.0")):
            m = (mid >= lo_i * CYC) & (mid < hi_i * CYC) & ok
            perf[f"frame_rate_{tag}"] = float(1.0 / np.median(raw[m])) if m.sum() > 3 else None
            perf[f"frame_interval_ms_{tag}"] = float(np.median(raw[m]) * 1000) if m.sum() > 3 else None
        perf["analyze_ms_median"] = float(np.median(tim[:, 1]))
        perf["total_ms_median"] = float(np.median(tim[:, 2]))
        perf["n_frames"] = int(tim.shape[0])
    if gstat.size:
        gg = gstat[np.isfinite(gstat[:, 3])]
        if gg.size:
            perf["fill_ratio_median"] = float(np.median(gg[:, 2]))
            perf["used_points_median"] = float(np.median(gg[:, 6]))
            perf["total_points_median"] = float(np.median(gg[:, 5]))
    json.dump(perf, open(f"{OUT}/perf.json", "w"), indent=1)

    total = N_SEG * CYC

    def deco(ax, y_text=None, fmt=None):
        for k in range(N_SEG):
            lo = k * CYC
            ax.axvline(lo, color="0.8", lw=0.5, ls="--")
            ax.axvspan(lo + DUR, lo + CYC, color="0.92")
            if y_text is not None:
                ax.text(lo + DUR / 2, y_text, fmt(k), ha="center", fontsize=6.5, color="0.35")
        ax.set_xlim(0, total); ax.grid(alpha=0.3)

    # ---- 图 1：波高 ----
    fig, ax = plt.subplots(figsize=(15, 5.2))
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
    deco(ax, 3.65, lambda k: f"{HS_LIST[k]:.1f}m\n{DIR_LIST[k]}°")
    ax.set_ylim(0, 4.0)
    ax.set_xlabel("t (s)"); ax.set_ylabel("Hs (m)")
    ax.set_title("第2.4轮 波高：真值 vs 集合谱 / ZC(集合谱×包络) / ZC H1/3 / SIG（50×50 m，2500 点/帧）")
    ax.legend(fontsize=8, ncol=3)
    fig.tight_layout(); fig.savefig(f"{OUT}/r24_hs.png", dpi=130); plt.close(fig)

    # ---- 图 2：周期 ----
    fig, ax = plt.subplots(figsize=(15, 4.4))
    for k in range(N_SEG):
        lo = k * CYC
        ax.hlines(5.1 * math.sqrt(HS_LIST[k]), lo, lo + DUR, color="k", lw=2.0)
    if grid.size:
        ax.plot(gt, grid[:, 2], color="tab:red", lw=1.0, label="集合谱 Tp")
        ax.plot(gt, grid[:, 3], color="tab:brown", lw=0.9, ls="--", label="集合谱 Tm")
    ax.plot(zt, zcol.get("fused_tp_spec_s", np.array([])), color="tab:blue", lw=1.0, label="ZC Tp(谱)")
    ax.plot(zt, zcol.get("fused_tp_zc_s", np.array([])), color="tab:olive", lw=0.9, ls="-.", label="ZC Tp(零上跨×1.15)")
    deco(ax)
    ax.set_xlabel("t (s)"); ax.set_ylabel("T (s)")
    ax.set_title("第2.4轮 周期：真值 5.1√Hs vs 集合谱 / ZC")
    ax.legend(fontsize=8, ncol=3)
    fig.tight_layout(); fig.savefig(f"{OUT}/r24_tp.png", dpi=130); plt.close(fig)

    # ---- 图 3：波向 ----
    fig, ax = plt.subplots(figsize=(15, 4.2))
    for k in range(N_SEG):
        lo = k * CYC
        ax.hlines(DIR_LIST[k], lo, lo + DUR, color="k", lw=2.0)
    if pdir.size:
        ax.plot(pdir[:, 0] - t0, pdir[:, 1], "o-", ms=2.5, lw=0.9, color="tab:blue", label="探针阵列")
    if gdir.size:
        ax.plot(gdir[:, 0] - t0, gdir[:, 1], "o-", ms=2, lw=0.7, color="tab:gray", alpha=0.75, label="梯度张量(0~180°)")
    deco(ax, 192, lambda k: f"{DIR_LIST[k]}°")
    ax.set_ylim(-10, 200)
    ax.set_xlabel("t (s)"); ax.set_ylabel("dir (deg)")
    ax.set_title("第2.4轮 浪向：真值 vs 探针阵列 / 梯度张量")
    ax.legend(fontsize=8, ncol=2)
    fig.tight_layout(); fig.savefig(f"{OUT}/r24_dir.png", dpi=130); plt.close(fig)

    # ---- 图 4：姿态（横摇/纵摇/垂荡） ----
    fig, axes = plt.subplots(3, 1, figsize=(15, 8.0), sharex=True)
    rt = rot[:, 0] - t0 if rot.size else np.array([])
    ht = hev[:, 0] - t0 if hev.size else np.array([])
    if rot.size:
        axes[0].plot(rt, rot[:, 1], color="tab:red", lw=0.7, label="roll 实测")
    axes[0].plot([], [], "k--", lw=1.4, label="理论 ±rms")
    for k in range(N_SEG):
        lo = k * CYC
        th = pose_rows[k]["roll_rms_th_deg"]
        axes[0].hlines([th, -th], lo, lo + DUR, color="k", lw=1.2, ls="--")
        axes[1].hlines([pose_rows[k]["pitch_rms_th_deg"], -pose_rows[k]["pitch_rms_th_deg"]], lo, lo + DUR,
                       color="k", lw=1.2, ls="--")
        axes[2].hlines([pose_rows[k]["heave_rms_th"], -pose_rows[k]["heave_rms_th"]], lo, lo + DUR,
                       color="k", lw=1.2, ls="--")
    if rot.size:
        axes[1].plot(rt, rot[:, 2], color="tab:blue", lw=0.7, label="pitch 实测")
    if hev.size:
        axes[2].plot(ht, hev[:, 1], color="tab:green", lw=0.7, label="heave 实测")
    axes[0].set_ylabel("横摇 (deg)")
    axes[0].set_title("第2.4轮 波致姿态：实测 vs 理论 rms（heave=Hs/4；"
                      "roll/pitch=(Hs/4)·k_eff·{sin,cos}θ，k_eff 为等能量离散有效波数）")
    axes[1].set_ylabel("纵摇 (deg)"); axes[2].set_ylabel("垂荡 (m)"); axes[2].set_xlabel("t (s)")
    for a in axes:
        deco(a)
        a.legend(fontsize=7, loc="upper right")
    axes[0].set_ylim(-3.0, 3.0); axes[1].set_ylim(-3.0, 3.0); axes[2].set_ylim(-1.2, 1.2)
    fig.tight_layout(); fig.savefig(f"{OUT}/r24_pose.png", dpi=130); plt.close(fig)

    # ---- 图 5：姿态 rms 随工况 ----
    fig, axes = plt.subplots(3, 1, figsize=(13, 7.8), sharex=True)
    xs = np.arange(1, N_SEG + 1)
    lab = [r["label"] for r in pose_rows]
    for ax, key_m, key_t, key_p, ylab in (
            (axes[0], "roll_rms_deg", "roll_rms_th_deg", "roll_rms_peak_deg", "横摇 rms (deg)"),
            (axes[1], "pitch_rms_deg", "pitch_rms_th_deg", "pitch_rms_peak_deg", "纵摇 rms (deg)"),
            (axes[2], "heave_rms_m", "heave_rms_th", None, "垂荡 rms (m)")):
        ax.bar(xs - 0.26, [p[key_m] for p in pose_rows], width=0.26, label="实测", color="tab:blue")
        ax.bar(xs, [p[key_t] for p in pose_rows], width=0.26,
               label="理论(k_eff 有效波数)", color="tab:orange")
        if key_p:
            ax.bar(xs + 0.26, [p[key_p] for p in pose_rows], width=0.26,
                   label="理论(k_p 谱峰近似)", color="0.75")
        ax.set_ylabel(ylab); ax.grid(alpha=0.3, axis="y"); ax.legend(fontsize=7)
    axes[2].set_xticks(xs); axes[2].set_xticklabels(lab, rotation=60, fontsize=7)
    axes[0].set_title("第2.4轮 波致姿态 rms：实测 vs k_eff 理论 vs 谱峰近似"
                      "（heave=Hs/4；roll/pitch=(Hs/4)·k·{sin,cos}θ，k_eff/k_p≈1.75）")
    fig.tight_layout(); fig.savefig(f"{OUT}/r24_pose_rms.png", dpi=130); plt.close(fig)

    # ---- 图 6：健康与性能 ----
    fig, axes = plt.subplots(3, 1, figsize=(15, 7.4), sharex=True)
    if sig.size:
        axes[0].plot(st, sig[:, 3], color="c", lw=0.9)
    axes[0].set_ylabel("潮位 (m)"); axes[0].set_title("潮位（真值 0）")
    if gstat.size:
        axes[1].plot(gstat[:, 0] - t0, gstat[:, 6], color="tab:blue", lw=0.8, label="网格有效点数 used")
        axes[1].plot(gstat[:, 0] - t0, gstat[:, 5], color="0.6", lw=0.6, ls=":", label="总点数 total")
        axes[1].legend(fontsize=7)
    axes[1].set_ylabel("点数（2500 点/帧采样）"); axes[1].set_title("点云/网格点数")
    if tim.size:
        axes[2].plot(tim[:, 0] - t0, tim[:, 2], color="0.35", lw=0.6, label="B 段 total_ms")
        axes[2].plot(tim[:, 0] - t0, tim[:, 1], color="tab:orange", lw=0.6, label="analyze_ms")
        axes[2].legend(fontsize=7)
    axes[2].set_ylabel("B 段耗时 (ms)"); axes[2].set_xlabel("t (s)")
    axes[2].set_title("重建节点 B 段单帧耗时（性能修复效果）")
    for a in axes:
        deco(a)
    fig.tight_layout(); fig.savefig(f"{OUT}/r24_health.png", dpi=130); plt.close(fig)

    # ---- 控制台汇总 ----
    print(f"输出: {OUT}")
    print(f"{'工况':>14s} {'集合谱Hm0':>10s} {'err':>7s} {'ZC Hm0':>9s} {'err':>7s} "
          f"{'ZC H1/3':>9s} {'err':>7s} {'SIG':>8s} {'err':>7s} | {'Tp_grid':>8s} {'Tp_zc':>7s} | "
          f"{'dir探针':>8s} {'err':>6s}")
    for r in rows:
        print(f"{r['label']:>14s} {r['grid_hm0']:10.3f} {r['grid_hm0_err']:6.1f}% {r['zc_hm0']:9.3f} {r['zc_hm0_err']:6.1f}% "
              f"{r['zc_h13']:9.3f} {r['zc_h13_err']:6.1f}% {r['sig_hs']:8.3f} {r['sig_hs_err']:6.1f}% | "
              f"{r['grid_tp']:8.2f} {r['zc_tp_spec']:7.2f} | {r['probe_dir']:8.1f} {r['probe_dir_err']:6.1f}")
    print("\n姿态（roll/pitch 理论用 k_eff 有效波数；括号为谱峰近似）:")
    print(f"{'工况':>14s} {'roll实测':>9s} {'roll理论':>9s} {'比':>6s} | "
          f"{'pitch实测':>10s} {'pitch理论':>10s} {'比':>6s} | "
          f"{'heave实测':>10s} {'heave理论':>10s} {'比':>6s}")
    for p in pose_rows:
        rr = p['roll_rms_deg'] / p['roll_rms_th_deg'] if p['roll_rms_th_deg'] > 1e-6 else float('nan')
        pr = p['pitch_rms_deg'] / p['pitch_rms_th_deg'] if p['pitch_rms_th_deg'] > 1e-6 else float('nan')
        hr = p['heave_rms_m'] / p['heave_rms_th'] if p['heave_rms_th'] > 1e-6 else float('nan')
        print(f"{p['label']:>14s} {p['roll_rms_deg']:9.3f} {p['roll_rms_th_deg']:9.3f} {rr:6.2f} | "
              f"{p['pitch_rms_deg']:10.3f} {p['pitch_rms_th_deg']:10.3f} {pr:6.2f} | "
              f"{p['heave_rms_m']:10.3f} {p['heave_rms_th']:10.3f} {hr:6.2f}")
    print("k_eff/k_p = %.3f（等能量离散 N=10, γ=3.3）" % pose_rows[0]['k_eff_over_kp'])
    print("性能:", json.dumps(perf, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
