#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在 §3.3 probe_dir 行后插入 12 张图。"""
P = "/home/ouc/catkin_ws/src/docs/report/20261020_round32_hole_count/第3.2轮实验结题报告.md"
lines = open(P).read().split("\n")
anchor_idx = None
for i, l in enumerate(lines):
    if l.startswith("- **probe_dir 探针阵列浪向本轮起有数据**"):
        anchor_idx = i
        break
assert anchor_idx is not None, "锚点未找到"
figs = [
    ("五格窗内中位谱对比", "fig_r32_median_spectra.png"),
    ("风浪分量有义波高 vs 剂量", "fig_r32_hs_wind_vs_dose.png"),
    ("涌浪分量有义波高 vs 剂量", "fig_r32_hs_swell_vs_dose.png"),
    ("分频段+双谱峰总览", "fig_r32_spec_overview_2x2.png"),
    ("风浪谱峰周期 vs 剂量", "fig_r32_tp_wind_vs_dose.png"),
    ("涌浪谱峰周期 vs 剂量：全程锁 20.0s", "fig_r32_tp_swell_vs_dose.png"),
    ("谱平均周期 Tm01 vs 剂量", "fig_r32_tm01_vs_dose.png"),
    ("上跨零点平均周期 Tm_zc vs 剂量", "fig_r32_tm_zc_vs_dose.png"),
    ("梯度浪向 vs 剂量", "fig_r32_graddir_vs_dose.png"),
    ("梯度浪向时序（本轮无 90° 级跳变）", "fig_r32_graddir_timeseries.png"),
    ("Tm_zc 误差 vs 剂量", "fig_r32_tm_err_vs_dose.png"),
    ("发布率 vs 剂量（soft 路径下仍 0.2–0.5）", "fig_r32_pubrate_vs_dose.png"),
]
ins = []
for title, fn in figs:
    ins.append("")
    ins.append("![%s](%s)" % (title, fn))
lines[anchor_idx + 1: anchor_idx + 1] = ins
open(P, "w").write("\n".join(lines))
print("已插入 %d 张图（锚点行 %d 后）" % (len(figs), anchor_idx + 1))
