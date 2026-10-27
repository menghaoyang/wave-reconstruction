#!/usr/bin/env python3
"""离线验证 ZC 链 kd-tree 探针分区（真实代码路径 update_and_publish_zero_crossing）。"""
import glob
import sys

import numpy as np

sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
import wave_reconstruction_method_zc as zc


class Stamp:
    def __init__(self, t):
        self._t = t

    def to_sec(self):
        return self._t


def check_partition(x, y, nx=3, ny=3, tag=""):
    centers, boxes = zc._build_auto_probe_centers(x, y, nx, ny, partition="kdtree")
    assert centers is not None and boxes is not None, "返回必须为 (centers, boxes) 元组"
    boxes = np.asarray(boxes, dtype=float)
    print(f"  [{tag}] 探针数={len(centers)} 盒数={len(boxes)}")
    # 盒不重叠：逐对检查矩形交叠面积
    ov = 0
    for i in range(len(boxes)):
        for j in range(i + 1, len(boxes)):
            x0 = max(boxes[i, 0], boxes[j, 0]); x1 = min(boxes[i, 1], boxes[j, 1])
            y0 = max(boxes[i, 2], boxes[j, 2]); y1 = min(boxes[i, 3], boxes[j, 3])
            if x1 > x0 and y1 > y0:
                ov += 1
    # 全覆盖：每点恰属一盒
    assign = zc.assign_probe_boxes(x, y, boxes)
    unassigned = int((assign < 0).sum())
    s = sum(int((assign == i).sum()) for i in range(len(boxes)))
    print(f"  [{tag}] 盒重叠对={ov} 未分配点={unassigned}/{x.size} 盒计数和={s} "
          f"{'✓' if ov == 0 and unassigned == 0 and s == x.size else '✗'}")
    for i, (cx, cy) in enumerate(centers):
        print(f"    P{i}({cx:+.2f},{cy:+.2f}) 盒x[{boxes[i,0]:+.1f},{boxes[i,1]:+.1f}] "
              f"y[{boxes[i,2]:+.1f},{boxes[i,3]:+.1f}] 点数={int((assign == i).sum())}")
    return ov == 0 and unassigned == 0 and s == x.size


def run_full(cell, nx=3, ny=3):
    files = sorted(glob.glob(f"/home/ouc/catkin_ws/wave_eval/{cell}_snaps/snap_*.npz"))
    print(f"== {cell} == 快照 {len(files)} 帧")
    # 第一帧：分区结构校验
    d0 = np.load(files[0])
    x0, y0 = np.asarray(d0["x"], float), np.asarray(d0["y"], float)
    m0 = np.isfinite(x0) & np.isfinite(y0)
    ok = check_partition(x0[m0], y0[m0], nx, ny, "分区")

    # 完整链：逐帧喂入
    state = {}
    for k, fp in enumerate(files):
        d = np.load(fp)
        pts = np.column_stack([np.asarray(d["x"], float),
                               np.asarray(d["y"], float),
                               np.asarray(d["z"], float)])
        res = zc.update_and_publish_zero_crossing(
            pts, Stamp(1700000000.0 + k * 0.1),
            detrend=True,
            zc_series=state, zc_series_mode="median",
            zc_probe_centers=None,
            zc_probe_radii=(1.5,), zc_probe_min_points=3,
            zc_probe_adaptive_enable=True,
            zc_use_peak_line=False, zc_line_axis="x",
            zc_window_sec=300.0,
            zc_min_period=2.5, zc_max_period=20.0,
            zc_smooth_window=5, zc_tp_mean_coeff=1.0,
            zc_min_waves=3, zc_min_waves_adaptive=False,
            zc_fusion_mode="median", zc_trim_ratio=0.2,
            zc_hs_median_window=5,
            zc_h_upper_env_enable=False,
            zc_h_upper_env_hm0_thresh=3.0,
            zc_h_upper_env_hm0_severe_thresh=6.0,
            zc_h_upper_env_top_ratio=0.3,
            zc_h_upper_env_blend_high=0.5,
            zc_h_upper_env_blend_severe=0.2,
            pub_params_zc=None,
            zc_probe_grid_nx=nx, zc_probe_grid_ny=ny,
            zc_probe_partition="kdtree",
            zc_probe_spec_enable=False, zc_ensemble_enable=False,
            zc_hm0_enable=False, zc_hs_ts_enable=False,
            publish=False, zc_probe_dir_enable=False,
        )
    boxes = state.get("probe_boxes")
    print(f"  [完整链] probe_boxes缓存={'✓' if boxes is not None else '✗'} "
          f"探针序列数={len(state.get('probe_series', []))}")
    counts = [len(s) for s in state.get("probe_series", [])]
    print(f"  [完整链] 各探针样本数={counts} 未覆盖探针={[i for i, c in enumerate(counts) if c == 0]}")
    if res is not None:
        hs = res.get("hs_h13") if isinstance(res, dict) else None
        tm = res.get("tm_mean") if isinstance(res, dict) else None
        print(f"  [完整链] 输出: {res if not isinstance(res, dict) else {k: res[k] for k in list(res)[:8]}}")
    print(f"  分区校验: {'✓' if ok else '✗'}")
    return ok


if __name__ == "__main__":
    run_full("r210_20261019_102711_m0_d45_c9")
    run_full("r210_20261019_102711_m1_d45_c9")
