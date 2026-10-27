#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""临时诊断：_probe_spectrum 调用前打印 ZC 序列 len/span 分布（验证后移除）。"""
P = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction.py"
src = open(P).read()
anchor = 'from wave_reconstruction_method_probe_grid import _probe_spectrum, mean_upcrossing_period'
assert src.count(anchor) == 1, src.count(anchor)
diag = (
    anchor + '\n'
    '\t\t\t\t_lns = [len(s) if s is not None else -1 for s in series_list]\n'
    '\t\t\t\t_spns = []\n'
    '\t\t\t\tfor _s in series_list:\n'
    '\t\t\t\t\ttry:\n'
    '\t\t\t\t\t\t_spns.append(round(_s[-1][0] - _s[0][0], 1) if len(_s) > 1 else 0.0)\n'
    '\t\t\t\t\texcept Exception:\n'
    '\t\t\t\t\t\t_spns.append(-1)\n'
    '\t\t\t\trospy.loginfo_throttle(10.0, "[r32diag] ZC序列 len=%s span=%s", _lns, _spns)\n'
)
src = src.replace(anchor, diag, 1)
open(P, "w").write(src)
print("诊断日志已加")
