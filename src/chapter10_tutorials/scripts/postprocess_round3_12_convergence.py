#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.12b 验收：修复后 5 格 probe_grid Hm0 收敛量化（对照 r40 修复前基线）。"""
import os
import numpy as np

OUTDIR = "/home/ouc/catkin_ws/wave_eval"
PFX_NEW = "r40_20261027_000606"   # 修复后
PFX_OLD = "r40_20261026_150207"   # 修复前基线
CELLS = ["h40", "h30", "h20", "h10", "h05"]
HS_TRUE = {"h40": 4.0, "h30": 3.0, "h20": 2.0, "h10": 1.0, "h05": 0.5}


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
    print("== R3.12b 验收：probe_grid Hm0 收敛（修复前 vs 修复后） ==")
    print("格 | Hs | 修复前 Hm0(err) n=%d | 修复后 Hm0(err) n=%d | 低估改善")
    for c in CELLS:
        hs = HS_TRUE[c]
        old = read_ma(os.path.join(OUTDIR, "%s_%s_probe_grid.csv" % (PFX_OLD, c)), 5)
        new = read_ma(os.path.join(OUTDIR, "%s_%s_probe_grid.csv" % (PFX_NEW, c)), 5)
        hm_o = old[:, 0] if old.shape[0] else np.array([])
        hm_n = new[:, 0] if new.shape[0] else np.array([])
        mo = float(np.median(hm_o[-300:])) if hm_o.size else float("nan")
        mn = float(np.median(hm_n[-300:])) if hm_n.size else float("nan")
        eo = (mo / hs - 1) * 100 if mo == mo else float("nan")
        en = (mn / hs - 1) * 100 if mn == mn else float("nan")
        print("%s | %.1f | %.3f(%+.1f%%) n=%d | %.3f(%+.1f%%) n=%d | %+.1fpt -> %+.1fpt" % (
            c, hs, mo, eo, hm_o.size, mn, en, hm_n.size, eo, en))
    # 修复后帧级/盒级健康（count_best/box_diag 分布）
    print()
    print("== 修复后帧级/盒级健康 ==")
    for c in CELLS:
        try:
            rows = []
            for i, line in enumerate(open(os.path.join(OUTDIR, "%s_%s_timing.csv" % (PFX_NEW, c)))):
                if i == 0:
                    continue
                q = line.rstrip().split(",")
                if len(q) < 20:
                    continue
                rows.append(float(q[17]))
            bc = np.array(rows).astype(int)
            p4 = 100.0 * np.mean(bc == 4)
        except Exception:
            p4 = float("nan")
        try:
            b = read_ma(os.path.join(OUTDIR, "%s_%s_box_diag.csv" % (PFX_NEW, c)), 5)
            n = b[:, 2].astype(int)
            p4b = 100.0 * np.mean(n == 4)
            nb = len(n)
        except Exception:
            p4b, nb = float("nan"), 0
        print("%s | 帧级 n=4 占比=%.1f%% | 盒级 n=4 占比=%.1f%% (box_diag %d 行)" % (c, p4, p4b, nb))


if __name__ == "__main__":
    main()
