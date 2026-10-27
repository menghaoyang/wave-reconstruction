#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.7 全口径精度统计（按算法分类，8 类）。

① 时域 4σ 有义波高（series.hs_4sigma_ts_m）
② 时域包络 SIG 有义波高（series.sig_hs_m）
③ 上跨零点法：ZC H1/3（series.zc_h13_m）+ Tm_zc（probe_grid.Tm_zc_s）
④ 波浪谱法（probe_grid 四探针集合谱）：Hm0（probe_grid.Hm0_m）+ 分带双 Tp（中位谱 argmax）+ Tm01
⑤ 探针阵列测向 probe_dir
⑥ 梯度测向 grad_dir
⑦ LSE 联合测向 dir_lse
⑧ LSE 一体化谱估计 lse_spectrum：Hm0 + 双 Tp（自适应带）+ Tm01 + θ
附：k = ⑧Hm0 / ①4σ

口径：末端 15 行（≈150 s 稳态）中位；谱分带取 330–620 s 窗中位谱 argmax。
真值：Hs、Tp1=5.1√Hs、Tp2=2Tp1、Tm01=解析 Ochi 双峰谱矩、dir=45°。
输出 wave_eval/r37_fullstat_metrics.csv。
"""
import csv
import glob
import math
import os

import numpy as np

OUTDIR = "/home/ouc/catkin_ws/wave_eval"
TAIL = 15
COMMON = np.arange(0.03, 0.5001, 0.002)
F_SWELL = (0.035, 0.070)
F_WIND = (0.070, 0.30)
F_ALL = (0.03, 0.50)
FRAC2, TP_RATIO, LAM1, LAM2 = 0.35, 2.0, 1.5, 3.0
CELLS = ["h40", "h30", "h20", "h10", "h05"]
HS_TRUE = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
DIR_TRUE = 45.0

_c = sorted(glob.glob(os.path.join(OUTDIR, "r37_*_manifest.csv")), key=os.path.getmtime)
PFX = os.path.basename(_c[-1])[:-len("_manifest.csv")]


def med(a):
    a = np.asarray(a, dtype=np.float64)
    a = a[a == a]
    return float(np.median(a)) if a.size else float("nan")


def col_tail_med(path, col, tail=TAIL):
    """CSV 表头命名列的末端 tail 行中位（跳 % 注释行）。"""
    if not os.path.exists(path):
        return float("nan")
    vals, header = [], None
    with open(path) as f:
        for line in f:
            if line.startswith("%"):
                continue
            p = line.rstrip("\n").split(",")
            if header is None:
                header = p
                try:
                    ci = header.index(col)
                except ValueError:
                    return float("nan")
                continue
            if len(p) <= ci:
                continue
            try:
                vals.append(float(p[ci]))
            except ValueError:
                continue
    return med(vals[-tail:]) if vals else float("nan")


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


def ochi_omega(om, hs_i, tp_i, lam):
    from math import gamma, pi
    wp = 2.0 * math.pi / tp_i
    return ((hs_i * hs_i / 4.0) * ((4.0 * lam + 1.0) / 4.0) ** lam / gamma(lam)
            * wp ** (4.0 * lam) * om ** (-(4.0 * lam + 1.0))
            * np.exp(-((4.0 * lam + 1.0) / 4.0) * (wp / om) ** 4))


def true_moments(hs):
    tp1 = 5.1 * math.sqrt(hs)
    tp2 = TP_RATIO * tp1
    hs1 = hs * math.sqrt(1.0 - FRAC2)
    hs2 = hs * math.sqrt(FRAC2)
    om = np.linspace(0.15, 12.0, 200000)
    S = ochi_omega(om, hs1, tp1, LAM1) + ochi_omega(om, hs2, tp2, LAM2)
    f = om / (2.0 * math.pi)
    Sf = S * 2.0 * math.pi
    m0 = float(np.trapz(Sf, f))
    m1 = float(np.trapz(f * Sf, f))
    return tp1, tp2, (m0 / m1 if m1 > 0 else float("nan"))


def band_argmax(freqs, S, lo, hi):
    m = (freqs >= lo) & (freqs <= hi)
    if not m.any():
        return float("nan")
    return float(freqs[m][int(np.argmax(S[m]))])


def band_hs(freqs, S, lo, hi):
    m = (freqs >= lo) & (freqs <= hi)
    if not m.any():
        return float("nan")
    f, s = freqs[m], S[m]
    return 4.0 * math.sqrt(max(float(np.trapz(s, f)), 0.0))


def tm01_of(freqs, S, lo, hi):
    m = (freqs >= lo) & (freqs <= hi)
    f, s = freqs[m], S[m]
    m0 = float(np.trapz(s, f))
    m1 = float(np.trapz(f * s, f))
    return float(m0 / m1) if m0 > 1e-12 and m1 > 0 else float("nan")


def main():
    rows = []
    print("== R3.7 全口径精度统计（按算法分类 8 类；末端 %d 行稳态中位）==" % TAIL)
    for c in CELLS:
        hs = HS_TRUE[c]
        tp1_t, tp2_t, tm01_t = true_moments(hs)
        ser = os.path.join(OUTDIR, "%s_%s_series.csv" % (PFX, c))
        pg = os.path.join(OUTDIR, "%s_%s_probe_grid.csv" % (PFX, c))
        # ①②③ 时域系
        hs_4sig = col_tail_med(ser, "hs_4sigma_ts_m")
        hs_sig = col_tail_med(ser, "sig_hs_m")
        zc_h13 = col_tail_med(ser, "zc_h13_m")
        # ③/④ probe_grid（MultiArray 展开：data0=Hm0_m, data1=Tp_spec_s, data2=Tm_zc_s）
        _tpg, _vpg = read_ma(pg, 5)
        _tpg_tail = _vpg[-TAIL:] if _vpg.shape[0] else _vpg
        hm0_spec_pg = med(_tpg_tail[:, 0]) if _tpg_tail.shape[0] else float("nan")
        tm_zc = med(_tpg_tail[:, 2]) if _tpg_tail.shape[0] else float("nan")
        tp_spec_pg = med(_tpg_tail[:, 1]) if _tpg_tail.shape[0] else float("nan")
        # ④ 中位谱分带
        stack = []
        path = os.path.join(OUTDIR, "%s_%s_probe_grid_spectrum.csv" % (PFX, c))
        t0 = None
        if os.path.exists(path):
            with open(path) as f:
                for line in f:
                    p = line.rstrip("\n").split(",")
                    if len(p) < 21:
                        continue
                    try:
                        t = int(p[0])
                        vals = np.array([float(x) for x in p[9:]], dtype=np.float64)
                    except ValueError:
                        continue
                    if vals.size < 4 or vals.size % 2:
                        continue
                    if t0 is None:
                        t0 = t
                    if 330.0 <= (t - t0) / 1e9 <= 620.0:
                        nf = vals.size // 2
                        fr, S = vals[:nf], vals[nf:]
                        ok = (fr >= 0.02) & (fr <= 0.6)
                        if ok.sum() > 8:
                            stack.append(np.interp(COMMON, fr[ok], S[ok]))
        if stack:
            S_med = np.median(np.vstack(stack), axis=0)
            tp_sw_spec = band_argmax(COMMON, S_med, *F_SWELL)
            tp_sw_spec = 1.0 / tp_sw_spec if tp_sw_spec > 0 else float("nan")
            tp_wd_spec = band_argmax(COMMON, S_med, *F_WIND)
            tp_wd_spec = 1.0 / tp_wd_spec if tp_wd_spec > 0 else float("nan")
            tm01_spec = tm01_of(COMMON, S_med, *F_ALL)
            hs_spec_total = band_hs(COMMON, S_med, *F_ALL)
        else:
            tp_sw_spec = tp_wd_spec = tm01_spec = hs_spec_total = float("nan")
        # ⑤⑥⑦ 浪向
        t_pd, v_pd = read_ma(os.path.join(OUTDIR, "%s_%s_probe_dir.csv" % (PFX, c)), 4)
        t_gd, v_gd = read_ma(os.path.join(OUTDIR, "%s_%s_grad_dir.csv" % (PFX, c)), 6)
        t_dl, v_dl = read_ma(os.path.join(OUTDIR, "%s_%s_dir_lse.csv" % (PFX, c)), 6)
        theta_pd = med(v_pd[-TAIL:, 0]) if v_pd.shape[0] else float("nan")
        theta_gd = med(v_gd[-TAIL:, 0]) if v_gd.shape[0] else float("nan")
        theta_dl = med(v_dl[-10:, 0]) if v_dl.shape[0] else float("nan")
        # ⑧ lse（10 字段）
        t_lse, v_lse = read_ma(os.path.join(OUTDIR, "%s_%s_lse_spectrum.csv" % (PFX, c)), 10)
        tail = v_lse[-TAIL:] if v_lse.shape[0] else v_lse
        theta_lse = med(tail[:, 0]); hm0_lse = med(tail[:, 2])
        tm01_lse = med(tail[:, 4]); tp_wa = med(tail[:, 8]); tp_sa = med(tail[:, 9])
        tk, vk = read_ma(os.path.join(OUTDIR, "%s_%s_lse_calib.csv" % (PFX, c)), 1)
        k_med = med(vk[:, 0]) if vk.size else float("nan")

        rows.append(dict(
            cell=c, hs_true=hs, tp1_true=tp1_t, tp2_true=tp2_t, tm01_true=tm01_t,
            # ①②③
            hs_4sigma=hs_4sig, hs_sig=hs_sig, zc_h13=zc_h13, tm_zc=tm_zc,
            # ④
            hm0_spec_pg=hm0_spec_pg, hs_spec_total=hs_spec_total,
            tp_wind_spec=tp_wd_spec, tp_swell_spec=tp_sw_spec,
            tp_spec_pg=tp_spec_pg, tm01_spec=tm01_spec,
            # ⑤⑥⑦
            theta_probe_dir=theta_pd, theta_grad_dir=theta_gd, theta_dir_lse=theta_dl,
            # ⑧
            theta_lse=theta_lse, hm0_lse=hm0_lse, tm01_lse=tm01_lse,
            tp_wind_a=tp_wa, tp_swell_a=tp_sa, k_med=k_med,
            n_spec_rows=len(stack)))

    keys = list(rows[0].keys())
    with open(os.path.join(OUTDIR, "r37_fullstat_metrics.csv"), "w") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow(r)

    e = lambda v, t: (" %+6.1f" % ((v / t - 1) * 100)) if v == v else "    —  "
    print("① 时域 4σ Hs : " + "  ".join("%s=%s" % (r["cell"], e(r["hs_4sigma"], r["hs_true"])) for r in rows))
    print("② SIG    Hs : " + "  ".join("%s=%s" % (r["cell"], e(r["hs_sig"], r["hs_true"])) for r in rows))
    print("③ ZC H1/3   : " + "  ".join("%s=%s" % (r["cell"], e(r["zc_h13"], r["hs_true"])) for r in rows))
    print("③ Tm_zc     : " + "  ".join("%s=%.2f(真%.2f,%+5.1f%%)" % (
        r["cell"], r["tm_zc"], r["tm01_true"],
        (r["tm_zc"] / r["tm01_true"] - 1) * 100) if r["tm_zc"] == r["tm_zc"] else "%s=—" % r["cell"] for r in rows))
    print("④ 谱 Hm0    : " + "  ".join("%s=%s" % (r["cell"], e(r["hm0_spec_pg"], r["hs_true"])) for r in rows))
    print("④ Tp_wind   : " + "  ".join("%s=%.2f(e%+.2f)" % (r["cell"], r["tp_wind_spec"], r["tp_wind_spec"] - r["tp1_true"]) for r in rows))
    print("④ Tp_swell  : " + "  ".join("%s=%.2f(e%+.2f)" % (r["cell"], r["tp_swell_spec"], r["tp_swell_spec"] - r["tp2_true"]) for r in rows))
    print("④ Tm01 谱   : " + "  ".join("%s=%s" % (r["cell"], e(r["tm01_spec"], r["tm01_true"])) for r in rows))
    print("⑤ probe_dir : " + "  ".join("%s=%s" % (r["cell"], "%.1f°(e%+.1f)" % (r["theta_probe_dir"], r["theta_probe_dir"] - DIR_TRUE)) if r["theta_probe_dir"] == r["theta_probe_dir"] else "%s=—" % r["cell"] for r in rows))
    print("⑥ grad_dir  : " + "  ".join("%s=%s" % (r["cell"], "%.1f°(e%+.1f)" % (r["theta_grad_dir"], r["theta_grad_dir"] - DIR_TRUE)) if r["theta_grad_dir"] == r["theta_grad_dir"] else "%s=—" % r["cell"] for r in rows))
    print("⑦ dir_lse   : " + "  ".join("%s=%s" % (r["cell"], "%.2f°(e%+.2f)" % (r["theta_dir_lse"], r["theta_dir_lse"] - DIR_TRUE)) if r["theta_dir_lse"] == r["theta_dir_lse"] else "%s=—" % r["cell"] for r in rows))
    print("⑧ lse Hm0   : " + "  ".join("%s=%s" % (r["cell"], e(r["hm0_lse"], r["hs_true"])) for r in rows))
    print("⑧ lse Tm01  : " + "  ".join("%s=%s" % (r["cell"], e(r["tm01_lse"], r["tm01_true"])) for r in rows))
    print("⑧ lse Tp_wd : " + "  ".join("%s=%.2f(e%+.2f)" % (r["cell"], r["tp_wind_a"], r["tp_wind_a"] - r["tp1_true"]) for r in rows))
    print("⑧ lse Tp_sw : " + "  ".join("%s=%.2f(e%+.2f)" % (r["cell"], r["tp_swell_a"], r["tp_swell_a"] - r["tp2_true"]) for r in rows))
    print("⑧ lse θ     : " + "  ".join("%s=%s" % (r["cell"], "%.2f°(e%+.2f)" % (r["theta_lse"], r["theta_lse"] - DIR_TRUE)) if r["theta_lse"] == r["theta_lse"] else "%s=—" % r["cell"] for r in rows))
    print("k  (⑧/①)   : " + "  ".join("%s=%s" % (r["cell"], "%.3f" % r["k_med"]) if r["k_med"] == r["k_med"] else "%s=—" % r["cell"] for r in rows))
    print("-> %s" % os.path.join(OUTDIR, "r37_fullstat_metrics.csv"))


if __name__ == "__main__":
    main()
