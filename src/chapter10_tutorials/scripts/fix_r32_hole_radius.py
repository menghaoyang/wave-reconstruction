#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.2 空白半径 1.5→1.0 修正。"""
P = "/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_round3_2_hole_count_sweep.sh"
src = open(P).read()
reps = [
    ("zero_density_hole_radius_range:=[1.5,1.5]", "zero_density_hole_radius_range:=[1.0,1.0]"),
    ("wander_hole_radius:=1.5", "wander_hole_radius:=1.0"),
]
for old, new in reps:
    n = src.count(old)
    print("替换 %d 处: %s" % (n, old))
    src = src.replace(old, new)
open(P, "w").write(src)
print("落盘完成")
