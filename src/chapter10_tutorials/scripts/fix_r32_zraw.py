#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""补 z_raw 定义行（TAB 缩进）。"""
P = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction_method_zc.py"
src = open(P).read()
old = "\t# 可选去趋势：直接在原始点云上拟合平面，避免倾斜导致的均值漂移\n\tif detrend:\n"
new = (
    "\t# 可选去趋势：直接在原始点云上拟合平面，避免倾斜导致的均值漂移。\n"
    "\t# R3.1：去趋势仅用于 ZC 上跨零点链；探针序列/集合谱改用原始 z（z_raw，\n"
    "\t# 保留长波——逐帧平面去趋势会削长波倾斜分量，是时域基线偏低的首要嫌疑）\n"
    "\tz_raw = z.copy()\n"
    "\tif detrend:\n"
)
assert src.count(old) == 1, "锚点命中 %d" % src.count(old)
src = src.replace(old, new, 1)
open(P, "w").write(src)
print("z_raw 定义已插入")
