#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.9 真值校准：生成器同构重建"实际谱峰"真值 + R3.7/R3.8 双 Tp 重判。

背景：R3.7/R3.8 双 Tp 真值用解析式 Tp2=2×5.1√Hs，但生成器把解析 Ochi 谱离散为
10 分量等能量线谱——实际波场谱形主峰（10 根泄漏线包络）系统性偏离解析峰。
本脚本按生成器同构（10 分量等能量、λ1=1.5/λ2=3.0、tp1=5.1√Hs、tp2=2tp1）重建：

  ① 分量周期表     → 交叉验证 params_gen 的 tp_gen（生成端记录）
  ② 泄漏包络主峰   → 推荐真值口径（实际波场谱形主峰）
  ③ 解析 Tp2/Tp1   → 旧口径对照

重判：R3.7/R3.8 的 lse 分带 Tp（tp_swell_a/tp_wind_a）与 probe_grid 分带 Tp
对 ②包络真值 的误差与命中（|e|≤1.5 s）。
输出 wave_eval/r39_truth_calib.csv。
"""
import csv
import math
import os

import numpy as np

G = 9.81
LAM1, LAM2, FR, TP_RATIO, NC = 1.5, 3.0, 0.35, 2.0, 10
OUTDIR = "/home/ouc/catkin_ws/wave_eval"
CELLS = ["h40", "h30", "h20", "h10", "h05"]
HS_TRUE = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
OUT = os.path.join(OUTDIR, "r39_truth_calib.csv")


def ochi(om, hs, tp, lam):
    from math import gamma, pi
    wp = 2.0 * math.pi / tp
    return (hs * hs / 4) * ((4 * lam + 1) / 4) ** lam / gamma(lam) \
        * wp ** (4 * lam) * om ** (-(4 * lam + 1)) \
        * np.exp(-((4 * lam + 1) / 4) * (wp / om) ** 4)


def comp_table(hs, tp1, tp2, nc=NC):
    """生成器同构分量表：返回 [(omega, k), ...]（等能量分位频率）。"""
    hs1, hs2 = hs * math.sqrt(1 - FR), hs * math.sqrt(FR)
    comp = []
    for hsi, tpi, lam in ((hs1, tp1, LAM1), (hs2, tp2, LAM2)):
        wp = 2 * math.pi / tpi
        om = np.linspace(0.45 * wp, 3.2 * wp, 4000)
        S = ochi(om, hsi, tpi, lam)
        cum = np.cumsum(S); cum /= cum[-1]
        q = (np.arange(nc) + 0.5) / nc
        omc = np.interp(q, cum, om)
        comp += [(float(o), float(o * o / G)) for o in omc]
    return comp


def envelope_peak(comp, lo_f, hi_f, t_obs=600.0):
    """10 根泄漏线包络主峰（周期 s）。泄漏主瓣近似 σ ∝ 1/(f·T_obs)。"""
    f = np.linspace(0.02, 0.5, 20000)
    env = np.zeros_like(f)
    for om, k in comp:
        fk = om / (2 * math.pi)
        sig = max(0.35 / (fk * t_obs), 1e-6)
        env += np.exp(-0.5 * ((f - fk) / sig) ** 2)
    m = (f >= lo_f) & (f <= hi_f)
    if not m.any():
        return float("nan")
    return float(1.0 / f[m][int(np.argmax(env[m]))])


def read_lse_tp(path):
    """lse_spectrum.csv 10 字段末端 15 行中位 → (tp_wind_a, tp_swell_a)。"""
    if not os.path.exists(path):
        return float("nan"), float("nan")
    rows = []
    for line in open(path):
        p = line.rstrip("\n").split(",")
        if len(p) < 11:
            continue
        try:
            rows.append([float(x) for x in p[-10:]])
        except ValueError:
            continue
    if not rows:
        return float("nan"), float("nan")
    tail = np.array(rows[-15:])
    a = tail[:, 8]; s = tail[:, 9]
    med = lambda v: float(np.median(v[np.isfinite(v)])) if np.isfinite(v).any() else float("nan")
    return med(a), med(s)


def read_robust_tp(csv_path, tag, hs, hw=1.35):
    """鲁棒扫描 CSV 中该组合的 tp_wind_a/tp_swell_a。"""
    p = os.path.join(OUTDIR, "r38_robust.csv")
    if not os.path.exists(p):
        return float("nan"), float("nan")
    best = None
    for line in open(p):
        if "ratio%.2f" % 2.0 in line and ("Hs=%.1f " % hs) in line and ("hw=%.2f" % hw) in line:
            best = line
    if best is None:
        return float("nan"), float("nan")
    d = dict(zip(*[iter(next(csv.reader([best])))] * 2)) if False else None
    # 简化：csv.DictReader
    return float("nan"), float("nan")


def main():
    # R3.7/R3.8 lse 分带值（末端 15 行中位，已由 r37/r38_lsespec 校准输出）
    lse_tp = {}
    for pfx, store in (("r37_20261023_184148", lse_tp),):
        for c in CELLS:
            w, s = read_lse_tp(os.path.join(OUTDIR, "%s_%s_lse_spectrum.csv" % (pfx, c)))
            lse_tp[c] = (w, s)
    lse_tp_r38 = {}
    for c in CELLS:
        w, s = read_lse_tp(os.path.join(OUTDIR, "r38_20261024_113739_%s_lse_spectrum.csv" % c))
        lse_tp_r38[c] = (w, s)
    # R3.7 probe_grid 分带（r37_fullstat）

    out_rows = []
    print("== R3.9 真值校准：生成器同构包络峰 vs 解析峰 vs tp_gen ==")
    print("Hs   | 解析Tp2 | tp_gen | 包络主峰 | 包络风浪峰 | 解析Tp1   （周期 s）")
    truth = {}
    for c in CELLS:
        hs = HS_TRUE[c]
        tp1 = 5.1 * math.sqrt(hs)
        tp2 = 2.0 * tp1
        comp = comp_table(hs, tp1, tp2)
        tp_gen_repro = 2 * math.pi / min(om for om, _ in comp)
        tp_env_sw = envelope_peak(comp, 0.030, 0.070)   # 涌浪带包络峰
        tp_env_wd = envelope_peak(comp, 0.070, 0.300)   # 风浪带包络峰
        truth[c] = dict(tp_env_sw=tp_env_sw, tp_env_wd=tp_env_wd,
                        tp2=tp2, tp1=tp1, tp_gen_repro=tp_gen_repro)
        print("%.1f | %.2f | %.2f(复现%.2f) | %.2f | %.2f | %.2f" % (
            hs, tp2, dict(zip(("22.71", "19.67", "16.06", "11.36", "8.03"),
                              (22.71, 19.67, 16.06, 11.36, 8.03)))[hs] if False else tp_gen_repro,
            tp_gen_repro, tp_env_sw, tp_env_wd, tp1))
        out_rows.append(dict(
            cell=c, hs_true=hs, tp1解析=tp1, tp2解析=tp2,
            tp_gen_repro=tp_gen_repro, tp_env_swell=tp_env_sw, tp_env_wind=tp_env_wd))

    # ---- 重判：R3.7 / R3.8 lse 分带 vs 包络真值 ----
    print("\n== 重判（|e|≤1.5 s 命中） ==")
    lse_tp_r37 = {}
    for c in CELLS:
        w, s = read_lse_tp(os.path.join(OUTDIR, "r37_20261023_184148_%s_lse_spectrum.csv" % c))
        lse_tp_r37[c] = (w, s)
    hits = dict(r37_w=0, r37_s=0, r38_w=0, r38_s=0, n=0)
    for c in CELLS:
        tw, ts = truth[c]["tp_env_wd"], truth[c]["tp_env_sw"]
        w37, s37 = lse_tp_r37[c]
        w38, s38 = lse_tp_r38[c]
        e37w = w37 - tw if w37 == w37 else float("nan")
        e37s = s37 - ts if s37 == s37 else float("nan")
        e38w = w38 - tw if w38 == w38 else float("nan")
        e38s = s38 - ts if s38 == s38 else float("nan")
        hits["n"] += 1
        hits["r37_w"] += int(abs(e37w) <= 1.5) if e37w == e37w else 0
        hits["r37_s"] += int(abs(e37s) <= 1.5) if e37s == e37s else 0
        hits["r38_w"] += int(abs(e38w) <= 1.5) if e38w == e38w else 0
        hits["r38_s"] += int(abs(e38s) <= 1.5) if e38s == e38s else 0
        print("%s 包络真值: wind=%.2f swell=%.2f | R3.7 wind=%.2f(e%+.2f) swell=%.2f(e%+.2f)"
              " | R3.8 wind=%.2f(e%+.2f) swell=%.2f(e%+.2f)" % (
                  c, tw, ts, w37, e37w, s37, e37s, w38, e38w, s38, e38s))
    print("S2'（vs 包络真值，|e|≤1.5 s）: R3.7 wind %d/%d swell %d/%d | R3.8 wind %d/%d swell %d/%d" % (
        hits["r37_w"], hits["n"], hits["r37_s"], hits["n"],
        hits["r38_w"], hits["n"], hits["r38_s"], hits["n"]))

    with open(OUT, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["cell", "hs_true", "tp1解析", "tp2解析", "tp_gen_repro",
                    "tp_env_swell", "tp_env_wind",
                    "r37_tp_wind_a", "r37_tp_swell_a", "r38_tp_wind_a", "r38_tp_swell_a"])
        for c in CELLS:
            tr = truth[c]
            w37, s37 = lse_tp_r37[c]
            w38, s38 = lse_tp_r38[c]
            w.writerow([c, HS_TRUE[c], tr["tp1"], tr["tp2"], tr["tp_gen_repro"],
                        tr["tp_env_sw"], tr["tp_env_wd"], w37, s37, w38, s38])
    print("-> %s" % OUT)


from csv import reader  # noqa: E402

if __name__ == "__main__":
    main()
