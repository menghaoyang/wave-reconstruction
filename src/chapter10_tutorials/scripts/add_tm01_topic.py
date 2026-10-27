#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""wave_reconstruction.py：probe_grid 链新增 /wave/probe_grid_tm01（谱平均周期 Tm01=m0/m1）。"""
P = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction.py"
src = open(P).read()

anchor = '\t\t\t\tself.pub_probe_grid_params.publish(msg)'
assert src.count(anchor) == 1, "锚点 %d" % src.count(anchor)
add = (
    anchor + '\n'
    '\t\t\t\t# R3.2：谱平均周期 Tm01 = m0/m1（Foxglove 周期面板/口径补全），独立小话题不动既有 schema\n'
    '\t\t\t\tdf_spec = float(freqs[1] - freqs[0]) if freqs.size > 1 else 1e-3\n'
    '\t\t\t\tm0_all = float(np.sum(spec) * df_spec)\n'
    '\t\t\t\tm1_all = float(np.sum(freqs * spec) * df_spec)\n'
    '\t\t\t\ttm01_val = (m0_all / m1_all) if m1_all > 1e-12 else float("nan")\n'
    '\t\t\t\tif not hasattr(self, "pub_probe_grid_tm01") or self.pub_probe_grid_tm01 is None:\n'
    '\t\t\t\t\tfrom std_msgs.msg import Float32 as _Float32\n'
    '\t\t\t\t\tself.pub_probe_grid_tm01 = rospy.Publisher(\n'
    '\t\t\t\t\t\t\t"/wave/probe_grid_tm01", _Float32, queue_size=2)\n'
    '\t\t\t\tself.pub_probe_grid_tm01.publish(Float32(data=float(tm01_val)))\n'
)
src = src.replace(anchor, add, 1)
open(P, "w").write(src)
print("Tm01 发布已加")
