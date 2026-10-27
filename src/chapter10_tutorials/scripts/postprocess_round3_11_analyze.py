#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.11 分析：盒内点数分布 / used 波动 与 Hm0 采集异常的关联定位。

数据源（r39_20261025_224901，16 路含 box_diag）：
  box_diag.csv      5 字段 × 每帧尾 20 条 = [t, probe_idx, n_pts, z_mean, z_std]
  probe_grid.csv    5 字段 = [Hm0_m, Tp_spec_s, Tm_zc_s, n_used, n_total]
  grid_stats.csv    6 字段 = [res, fill_ratio, mean_count, area_m2, total_points, used_points]

分析：
  A. 逐格盒内点数 n_pts 分布（直方图均值/分位）与 Hm0_m 采集水平对照
  B. n_pts 分组 Hm0 差（n_pts=4 帧 vs n_pts<4 帧）
  C. used<4 帧占比与 Hm0 低估幅度相关
  D. z_std（盒内 4 点波面离散度）分布——空间涨落直接观测
输出 wave_eval/r39_boxdiag_analysis.csv。
"""
import math
import os

import numpy as np

OUTDIR = "/home/ouc/catkin_ws/wave_eval"
PFX = "r40_20261026_150207"
CELLS = ["h40", "h30", "h20", "h10", "h05"]
HS_TRUE = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}
OUT = os.path.join(OUTDIR, "r39_boxdiag_analysis.csv")


def read_ma(path, n):
    if not os.path.exists(path):
        return np.zeros((0, n))
    rows = []
    for line in open(path):
        q = line.rstrip("\n").split(",")
        if len(q) < 1 + n:
            continue
        try:
            rows.append([float(x) for x in q[-n:]])
        except ValueError:
            continue
    return np.array(rows)


def main():
    out = []
    print("== R3.11 盒内点数分布 与 Hm0 采集异常关联 ==")
    print("格 | Hs | box_diag帧数 | n_pts中位/均值 | n_pts=4占比 | z_std中位 | "
          "Hm0_m中位(err) | lse Hm0(err)")
    for c in CELLS:
        hs = HS_TRUE[c]
        bd = read_ma(os.path.join(OUTDIR, "%s_%s_box_diag.csv" % (PFX, c)), 5)
        pg = read_ma(os.path.join(OUTDIR, "%s_%s_probe_grid.csv" % (PFX, c)), 5)
        lse = read_ma(os.path.join(OUTDIR, "%s_%s_lse_spectrum.csv" % (PFX, c)), 10)
        n_pts = bd[:, 2] if bd.shape[0] else np.array([])
        z_std = bd[:, 4] if bd.shape[0] else np.array([])
        hm = pg[:, 0] if pg.shape[0] else np.array([])
        hm_lse = lse[:, 2] if lse.shape[0] else np.array([])
        n_med = float(np.median(n_pts)) if n_pts.size else float("nan")
        n_mean = float(np.mean(n_pts)) if n_pts.size else float("nan")
        p4 = 100.0 * float(np.mean(n_pts >= 4)) if n_pts.size else float("nan")
        zs = float(np.median(z_std)) if z_std.size else float("nan")
        hm_med = float(np.median(hm[-300:])) if hm.size else float("nan")
        hm_lse_med = float(np.median(hm_lse[-15:])) if hm_lse.size else float("nan")
        e_pg = (hm_med / hs - 1) * 100 if hm_med == hm_med else float("nan")
        e_lse = (hm_lse_med / hs - 1) * 100 if hm_lse_med == hm_lse_med else float("nan")
        out.append(dict(cell=c, hs_true=hs, bd_frames=bd.shape[0],
                        n_pts_med=n_med, n_pts_mean=n_mean, p4_pct=p4, z_std_med=zs,
                        hm0_pg_med=hm_med, err_pg=e_pg,
                        hm0_lse_med=hm_lse_med, err_lse=e_lse))
        print("%s | %.1f | %d | %.0f/%.2f | %.0f%% | %.4f | %.3f(%+.1f%%) | %.3f(%+.1f%%)" % (
            c, hs, bd.shape[0], n_med, n_mean, p4, zs, hm_med, e_pg, hm_lse_med, e_lse))

    # B. n_pts 分组 Hm0 差（每格）
    print("\n-- B. n_pts 分组 Hm0_m（盒均值随盒内点数的变化） --")
    for c in CELLS:
        bd = read_ma(os.path.join(OUTDIR, "%s_%s_box_diag.csv" % (PFX, c)), 5)
        pg = read_ma(os.path.join(OUTDIR, "%s_%s_probe_grid.csv" % (PFX, c)), 5)
        if bd.shape[0] < 20 or pg.shape[0] < 20:
            continue
        n_pts = bd[:, 2]; zm = bd[:, 3]
        m4 = np.abs(n_pts - 4) < 0.1
        m1 = (n_pts >= 1) & (n_pts <= 2)
        s4 = float(np.std(zm[m4])) if m4.sum() > 5 else float("nan")
        s1 = float(np.std(zm[m1])) if m1.sum() > 5 else float("nan")
        print("%s: n_pts=4 帧 z_mean std=%.4f (%d帧) | n_pts=1-2 帧 std=%.4f (%d帧)" % (
            c, s4, m4.sum(), s1, m1.sum()))

    with open(OUT, "w", newline="") as f:
        import csv
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        for r in out:
            w.writerow(r)
    print("-> %s" % OUT)


if __name__ == "__main__":
    main()
