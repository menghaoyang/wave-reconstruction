#!/usr/bin/env python3
"""离线验证 3×3 不重叠探针配置（真实代码路径 update_probe_grid）。"""
import glob
import sys

import numpy as np

sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
from wave_reconstruction_method_probe_grid import update_probe_grid


class Stamp:
    def __init__(self, t):
        self._t = t

    def to_sec(self):
        return self._t


def run(cell, nx=3, ny=3, radius=1.5):
    files = sorted(glob.glob(f"/home/ouc/catkin_ws/wave_eval/{cell}_snaps/snap_*.npz"))
    state = {}
    cnt_acc = np.zeros(nx * ny)
    tot_list = []
    for k, fp in enumerate(files):
        d = np.load(fp)
        pts = np.column_stack([d["x"], d["y"], d["z"]])
        update_probe_grid(pts, Stamp(1700000000.0 + k * 0.1), state,
                          nx=nx, ny=ny, radius_m=radius, min_points=1,
                          series_mode="median", window_sec=300.0,
                          compute_period=5.0, min_period=2.5, max_period=20.0)
        x, y = pts[:, 0], pts[:, 1]
        cnt = np.zeros(nx * ny)
        for i in range(nx * ny):
            cx, cy = state["centers"][i]
            m = (np.abs(x - cx) <= radius) & (np.abs(y - cy) <= radius)
            cnt[i] = m.sum()
        cnt_acc += cnt
        tot_list.append(int(np.isfinite(pts[:, 2]).sum()))
    centers = state["centers"]
    print(f"== {cell} ==  探针数={len(centers)}")
    for i, (cx, cy) in enumerate(centers):
        print(f"   P{i}({cx:+.2f},{cy:+.2f}) 累计点数={cnt_acc[i]:.0f}")
    print(f"   每帧总点数: min={min(tot_list)} max={max(tot_list)}")
    # 不重叠校验：前 5 帧，各盒计数之和 vs 帧总点数
    ok = True
    for fp in files[:5]:
        d = np.load(fp)
        x, y = d["x"], d["y"]
        tot = x.size
        s = sum(int(((np.abs(x - state["centers"][i, 0]) <= 1.5) &
                     (np.abs(y - state["centers"][i, 1]) <= 1.5)).sum())
                for i in range(nx * ny))
        if s != tot:
            ok = False
            print(f"   ⚠ {fp.split('/')[-1]}: 盒计数和 {s} ≠ 总点 {tot}")
    print(f"   不重叠（每点恰属一盒）: {'✓' if ok else '需复查'}")
    print(f"   每盒平均点数: {cnt_acc[-1] / len(files) / (nx * ny):.1f}")


if __name__ == "__main__":
    run("r210_20261019_102711_m0_d45_c9")
    run("r210_20261019_102711_m1_d45_c9")
    run("r210_20261019_102711_m2_d45_c9")
