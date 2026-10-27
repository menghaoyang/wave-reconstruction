#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.2 探针布局修复：3×3→2×2（分位中心 ±1，r=1.0 圆恰好相切铺满、避免边缘出窗）。

同时：used=1 根因说明——build_grid_centers 用分位边界均值做中心，6×6 域 3×3
角盒中心 (±2,±2)，r=1.0 圆覆盖不到域四角且边缘盒点数骤减 → 多盒 <min_points
被剔 → used=1。2×2 中心 (±1,±1)，r=1.0 圆距边 2.0>1.0 全在窗内、四圆相切铺满。
"""
P = "/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_round3_2_hole_count_sweep.sh"
src = open(P).read()
old = '    zc_probe_radii:="$PROBE_R" \\'
new = '    zc_probe_radii:="$PROBE_R" \\\n    probe_grid_nx:="2" probe_grid_ny:="2" \\'
assert src.count(old) == 1, src.count(old)
src = src.replace(old, new, 1)
# 注释同步
src = src.replace(
    'echo " 探针     : grid 圆盒 r=1.0m（zc_probe_partition=grid，无 kdtree）"',
    'echo " 探针     : grid 圆盒 r=1.0m × 2×2 布局（圆心 ±1，相切铺满，无 kdtree）"')
open(P, "w").write(src)
print("2×2 布局已写入")
