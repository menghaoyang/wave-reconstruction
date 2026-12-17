#!/usr/bin/env python3
"""R6.28 逐会话看 LSE Tp 的卡死情况（对比修复前后）。"""
import csv
import glob
import sys

import numpy as np


def c(rs, n):
    o = []
    for r in rs:
        try:
            o.append(float(r[n]))
        except Exception:
            o.append(float("nan"))
    return np.asarray(o, float)


def main():
    pats = sys.argv[1:] or ["/home/ouc/wave_data/csv/2*/wave_estimators_part000.csv"]
    out = []
    for p in sorted(glob.glob(pats[0])):
        s = p.split("/")[-2]
        try:
            rs = list(csv.DictReader(open(p, errors="replace")))
        except Exception:
            continue
        if len(rs) < 50:
            continue
        lse = c(rs, "lse_tp_s")
        pg = c(rs, "pg_tp_spec_s")
        zc = c(rs, "zc_tp_spec_s") if (rs and "zc_tp_spec_s" in rs[0]) else c(rs, "pg_tp_spec_s")
        gl = lse[np.isfinite(lse) & (lse > 0)]
        gp = pg[np.isfinite(pg) & (pg > 0)]
        gz = zc[np.isfinite(zc) & (zc > 0)]
        if gl.size < 30:
            out.append((s, len(rs), gl.size, float("nan"), 0, 0.0,
                        np.nan if gp.size == 0 else float(np.median(gp))))
            continue
        u, cnt = np.unique(np.round(gl, 3), return_counts=True)
        out.append((s, len(rs), gl.size, float(np.median(gl)), u.size,
                    100.0 * cnt.max() / gl.size,
                    np.nan if gp.size == 0 else float(np.median(gp))))
    print("%-22s %6s %6s %9s %7s %8s %9s"
          % ("session", "rows", "lse_n", "lse中位", "唯一值", "top%", "pg中位"))
    for s, n, ln, md, nu, top, pm in out[-14:]:
        print("%-22s %6d %6d %9.3f %7d %7.1f%% %9.3f"
              % (s, n, ln, md, nu, top, pm))
    print("\n会话总数 %d（仅显示最近 14 个）" % len(out))


if __name__ == "__main__":
    main()
