#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""定位 _update_probe_grid 入口节流行精确字节。"""
P = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction.py"
lines = open(P).read().split("\n")
for i, l in enumerate(lines, 1):
    if "last_probe_grid_compute" in l:
        print("%d: %r" % (i, l))
