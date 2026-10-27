#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.6 全口径精度统计总表：4 Hs + 2 Tp + 2 Tm + lse 浪向。

口径矩阵（每格 9 量）：
- 有义波高 ×4：4σ 时序、lse_spectrum Hm0、probe_grid 四探针谱 Hs_total、ZC h13
- 谱峰周期 ×2：Tp_swell（0.035–0.070 Hz）、Tp_wind（0.070–0.30 Hz）——probe_grid 谱
  分带 argmax（lse 分带值未发布，遗留-2）；另附 lse 全带 tp_s 单值对照
- 平均周期 ×2：Tm01（lse 一体化 m1/m0 与 probe_grid 谱 m1/m0 双版）、Tm_zc（probe_grid）
- lse 浪向：Stage A θ（另附独立 dir_lse θ）

谱源：probe_grid_spectrum.csv（行尾 freqs[nf]+S[nf]），窗 330–620 s，R2.9 口径：
各行谱插值到公共轴 0.03:0.002:0.50 后逐频中位。
真值：Hs_total、Hs_swell=Hs√0.35、Hs_wind=Hs√0.65、Tp_wind=10.2、Tp_swell=20.4、dir=45°。

输出：wave_eval/r36_fullstat_metrics.csv。
"""
import csv
import glob
import math
import os

import numpy as np

OUTDIR = "/home/ouc/catkin_ws/wave_eval"
WIN_LO, WIN_HI = 330.0, 620.0
TAIL_N = 15
COMMON = np.arange(0.03, 0.5001, 0.002)
F_SWELL = (0.035, 0.070)
F_WIND = (0.070, 0.30)
F_ALL = (0.03, 0.50)
CELLS = ["h40", "h30", "h20", "h10", "h05"]
HS_TRUE = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
DIR_TRUE = 45.0
# Ochi 双峰真值（wave_gen_local_r210：ochi_bimodal、λ1=1.5/λ2=3.0、frac2=0.35、
# tp_auto=True → **Tp 随 Hs 变**：Tp1=5.1√Hs（风浪）、Tp2=2·Tp1（涌浪））
FRAC2, TP_RATIO, LAM1, LAM2 = 0.35, 2.0, 1.5, 3.0


def tp_true(hs):
    tp1 = 5.1 * math.sqrt(hs)
    return tp1, tp_ratio_mul(tp1)


def tp_ratio_mul(tp1):
    return TP_RATIO * tp1


def ochi_omega(om, hs_i, tp_i, lam):
    """Ochi-Hubble 单峰谱（ω 域，∫S dω = hs_i²/16，与生成器同式）。"""
    from math import gamma, pi
    wp = 2.0 * pi / tp_i
    return ((hs_i * hs_i / 4.0) * ((4.0 * lam + 1.0) / 4.0) ** lam / gamma(lam)
            * wp ** (4.0 * lam) * om ** (-(4.0 * lam + 1.0))
            * np.exp(-((4.0 * lam + 1.0) / 4.0) * (wp / om) ** 4))


def true_moments(hs):
    """解析双峰真值谱矩：返回 (Hs_check, Tm01_true, Tp1, Tp2)。"""
    tp1, tp2 = tp_true(hs)
    hs1 = hs * math.sqrt(1.0 - FRAC2)
    hs2 = hs * math.sqrt(FRAC2)
    om = np.linspace(0.15, 12.0, 200000)
    S_om = ochi_omega(om, hs1, tp1, LAM1) + ochi_omega(om, hs2, tp2, LAM2)
    f = om / (2.0 * math.pi)
    S_f = S_om * 2.0 * math.pi          # ω 谱→f 谱
    m0 = float(np.trapz(S_f, f))
    m1 = float(np.trapz(f * S_f, f))
    return 4.0 * math.sqrt(m0), (m0 / m1 if m1 > 0 else float("nan")), tp1, tp2

_cands = sorted(glob.glob(os.path.join(OUTDIR, "r36_*_manifest.csv")), key=os.path.getmtime)
PFX = os.path.basename(_cands[-1])[:-len("_manifest.csv")]


def med(a):
    a = np.asarray(a, dtype=np.float64)
    a = a[a == a]
    return float(np.median(a)) if a.size else float("nan")


def read_csv_named(path):
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        return {r["cell"]: r for r in csv.DictReader(f)}


def read_simple_csv(path):
    """返回 list[dict]（首行为表头）。"""
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return list(csv.DictReader(f))


def read_multiarray_tail_med(path, n_vals, tail=TAIL_N, col=0):
    """Float32MultiArray 展开 CSV 末端 tail 行第 col 值的中位。"""
    if not os.path.exists(path):
        return float("nan")
    vals = []
    with open(path) as f:
        for line in f:
            p = line.rstrip("\n").split(",")
            if len(p) < 1 + n_vals:
                continue
            try:
                [float(x) for x in p[-n_vals:]]
                vals.append(float(p[-n_vals + col]))
            except ValueError:
                continue
    return med(vals[-tail:]) if vals else float("nan")


def band_metrics(freqs, S, lo, hi):
    m = (freqs >= lo) & (freqs <= hi)
    if not m.any():
        return float("nan"), float("nan")
    f, s = freqs[m], S[m]
    hs = 4.0 * math.sqrt(max(float(np.trapz(s, f)), 0.0))
    tp = float(f[int(np.argmax(s))]) if s.size else float("nan")
    return hs, tp


def tm01_of(freqs, S, lo, hi):
    m = (freqs >= lo) & (freqs <= hi)
    f, s = freqs[m], S[m]
    m0 = float(np.trapz(s, f))
    m1 = float(np.trapz(f * s, f))
    return float(m0 / m1) if m0 > 1e-12 and m1 > 1e-12 else float("nan")


def main():
    spec = read_csv_named(os.path.join(OUTDIR, "r36_spec_metrics.csv"))
    four = read_csv_named(os.path.join(OUTDIR, "r36_four_hs_metrics.csv"))
    lse = read_csv_named(os.path.join(OUTDIR, "r36_lsespec_metrics.csv"))
    dose = read_csv_named(os.path.join(OUTDIR, "r36_dose_metrics.csv"))

    rows = []
    print("== R3.6 全口径精度统计（谱窗 %.0f–%.0f s，中位谱 R2.9 口径）==" % (WIN_LO, WIN_HI))
    for c in CELLS:
        # --- probe_grid 四探针谱（中位谱） ---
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
                    if WIN_LO <= (t - t0) / 1e9 <= WIN_HI:
                        nf = vals.size // 2
                        fr, S = vals[:nf], vals[nf:]
                        ok = (fr >= 0.02) & (fr <= 0.6)
                        if ok.sum() > 8:
                            stack.append(np.interp(COMMON, fr[ok], S[ok]))
        if stack:
            S_med = np.median(np.vstack(stack), axis=0)
            hs_total, tp_all = band_metrics(COMMON, S_med, *F_ALL)
            hs_sw, tp_sw = band_metrics(COMMON, S_med, *F_SWELL)
            hs_wd, tp_wd = band_metrics(COMMON, S_med, *F_WIND)
            tm01_spec = tm01_of(COMMON, S_med, *F_ALL)
        else:
            hs_total = hs_sw = hs_wd = tp_all = tp_sw = tp_wd = tm01_spec = float("nan")

        g = lse.get(c, {})
        d = dose.get(c, {})
        fr_ = four.get(c, {})
        hs_sig = read_multiarray_tail_med(
            os.path.join(OUTDIR, "%s_%s_params_sig.csv" % (PFX, c)), 4, col=0)
        tp1_t, tp2_t = tp_true(HS_TRUE[c])
        _, tm01_true, _, _ = true_moments(HS_TRUE[c])
        rows.append(dict(
            cell=c, hs_true=HS_TRUE[c],
            # 5 Hs（谱总量与 §4.2 fourhs 口径同源；+时域 sig）
            hs_4sigma=float(fr_.get("four_sigma", "nan")),
            hs_sig=hs_sig,
            hs_lse=float(g.get("hm0_m", "nan")),
            hs_spec_total=float(fr_.get("spec_hm0", "nan")) or hs_total,
            hs_zc=float(fr_.get("zc_h13", "nan")),
            # 2 Tp（分带，probe_grid 谱 R2.9 窗口径；真值 Hs 依赖）
            tp1_true=tp1_t, tp2_true=tp2_t, tm01_true=tm01_true,
            tp_swell=tp_sw, tp_wind=tp_wd, tp_swell_s=(1.0 / tp_sw if tp_sw > 0 else float("nan")),
            tp_wind_s=(1.0 / tp_wd if tp_wd > 0 else float("nan")),
            tp_lse_allband=float(g.get("tp_s", "nan")),
            # 2 Tm
            tm01_lse=float(g.get("tm01_s", "nan")),
            tm01_spec=tm01_spec,
            tm_zc=float(d.get("tm_zc_med", "nan")),
            # 分带 Hs（顺带记录）
            hs_spec_swell=hs_sw, hs_spec_wind=hs_wd,
            # 浪向
            theta_lse=float(g.get("theta_deg", "nan")),
            theta_dirlse=float(g.get("dirlse_theta_deg", "nan")),
            n_spec_rows=len(stack)))

    with open(os.path.join(OUTDIR, "r36_fullstat_metrics.csv"), "w") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for r in rows:
            w.writerow(r)

    hdr = ("格   Hs真  | 4σ_ts   sig    lseHm0  谱Hs    ZC    | Tp2真  Tp_sw  Tp1真  Tp_wd | "
           "Tm01真 Tm01lse Tm01谱 Tm_zc  | θ_lse")
    print(hdr)
    for r in rows:
        print("%-4s %4.1f | %6.3f %5.3f %6.3f %6.3f %5.3f | %5.2f %5.2f %5.2f %5.2f | "
              "%5.2f %6.2f %5.2f %5.2f | %6.2f" % (
                  r["cell"], r["hs_true"], r["hs_4sigma"], r["hs_sig"], r["hs_lse"],
                  r["hs_spec_total"], r["hs_zc"], r["tp2_true"], r["tp_swell_s"],
                  r["tp1_true"], r["tp_wind_s"], r["tm01_true"], r["tm01_lse"],
                  r["tm01_spec"], r["tm_zc"], r["theta_lse"]))
    # 误差%（周期真值 Hs 依赖）
    print("-- 相对误差%（Hs/%、Tm01/%；Tp 误差为 s）--")
    for r in rows:
        e = lambda v, t: (" %+6.1f" % ((v / t - 1) * 100)) if v == v else "    —  "
        print("%-4s Hs: 4σ%s sig%s lse%s 谱%s ZC%s | Tp_sw=%5.2f(e%+5.2f) Tp_wd=%5.2f(e%+5.2f) | "
              "Tm01真值%.2f: lse%s 谱%s ZC%s | θe=%s" % (
                  r["cell"], e(r["hs_4sigma"], r["hs_true"]), e(r["hs_sig"], r["hs_true"]),
                  e(r["hs_lse"], r["hs_true"]), e(r["hs_spec_total"], r["hs_true"]),
                  e(r["hs_zc"], r["hs_true"]),
                  r["tp_swell_s"], r["tp_swell_s"] - r["tp2_true"],
                  r["tp_wind_s"], r["tp_wind_s"] - r["tp1_true"],
                  r["tm01_true"], e(r["tm01_lse"], r["tm01_true"]),
                  e(r["tm01_spec"], r["tm01_true"]), e(r["tm_zc"], r["tm01_true"]),
                  ("%.2f°" % (r["theta_lse"] - DIR_TRUE)) if r["theta_lse"] == r["theta_lse"] else "—"))
    print("-> %s" % os.path.join(OUTDIR, "r36_fullstat_metrics.csv"))


if __name__ == "__main__":
    main()
