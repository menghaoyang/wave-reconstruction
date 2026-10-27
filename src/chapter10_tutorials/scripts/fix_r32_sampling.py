#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""R3.2 采样节流修复：删 _update_probe_grid 入口 5s 节流（采样每帧，计算仍 5s 节流）。"""
P = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction.py"
src = open(P).read()
old = (
    '\t\tt_now = float(stamp.to_sec()) if hasattr(stamp, "to_sec") else 0.0\n'
    '\t\tlast = getattr(self, "last_probe_grid_compute", None)\n'
    '\t\tif last is not None and (t_now - last) < self.probe_grid_period:\n'
    '\t\t\treturn\n'
    '\t\tseries_list = None\n'
)
new = (
    '\t\tt_now = float(stamp.to_sec()) if hasattr(stamp, "to_sec") else 0.0\n'
    '\t\t# R3.2 修复：采样每帧执行（原入口 5s 节流致每序列仅 ~60 样本 <\n'
    '\t\t# _probe_spectrum 的 64 门限 → used=1、谱统计失真）；谱计算仍由\n'
    '\t\t# update_probe_grid 内部 last_compute 按 probe_grid_period 节流\n'
    '\t\tseries_list = None\n'
)
assert src.count(old) == 1, "锚点命中 %d" % src.count(old)
src = src.replace(old, new, 1)
open(P, "w").write(src)
print("入口节流已移除")
