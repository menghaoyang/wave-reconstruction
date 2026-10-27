#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""查 probe_grid_params 发布行的真实缩进与上下文。"""
P = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction.py"
lines = open(P).read().split("\n")
for i, l in enumerate(lines, 1):
    if "pub_probe_grid_params.publish" in l:
        for j in range(max(1, i - 3), min(len(lines), i + 3) + 1):
            print("%d: %r" % (j, lines[j - 1][:90]))
        print("---")
