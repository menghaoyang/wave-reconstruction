#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import math
import numpy as np

path = "/home/ouc/catkin_ws/wave_eval/r32_20261020_232509_rn2_probe_grid.csv"
LO, HI = 330.0, 620.0
tm_raw, pu_raw = [], []
t0 = None
with open(path) as f:
    for line in f:
        p = line.rstrip("\n").split(",")
        if len(p) < 5:
            continue
        try:
            t = float(p[0])
            tail = [float(x) for x in p[-5:]]
        except ValueError:
            continue
        if t0 is None:
            t0 = t
        if t > 1e11:
            t_s = (t - t0) / 1e9
        else:
            t_s = t - t0
        tm_raw.append((t_s, tail[-3]))
        pu_raw.append((t_s, tail[-2]))

def med(pairs):
    vals = [v for t, v in pairs if LO <= t <= HI and math.isfinite(v)]
    return (float(np.median(vals)), len(vals), sorted(set(vals))) if vals else (float("nan"), 0, [])

m = med(tm_raw)
p = med(pu_raw)
print("Tm 窗内: med=%.3f n=%d 值域=%s" % (m[0], m[1], m[2]))
print("used 窗内: med=%.1f n=%d 值域=%s" % (p[0], p[1], p[2]))
print("全文件行数/首末相对时间:", len(tm_raw), tm_raw[0][0] if tm_raw else None, tm_raw[-1][0] if tm_raw else None)
