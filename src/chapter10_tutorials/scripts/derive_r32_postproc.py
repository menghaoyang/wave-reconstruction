#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""派生 R3.2 后处理脚本（四份），PFX 改 r32 且自动探测最新前缀。"""
import re

D = "/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/"
pairs = [
    ("postprocess_round3_1.py", "postprocess_round3_2.py"),
    ("postprocess_round3_1_spec.py", "postprocess_round3_2_spec.py"),
    ("postprocess_round3_1_fourhs.py", "postprocess_round3_2_fourhs.py"),
    ("postprocess_round3_1_figs.py", "postprocess_round3_2_figs.py"),
]
DETECT = (
    'import glob as _g\n'
    '_cands = sorted(_g.glob(os.path.join(OUTDIR if "OUTDIR" in dir() else "/home/ouc/catkin_ws/wave_eval", "r32_*_manifest.csv")), key=os.path.getmtime)\n'
    'assert _cands, "无 r32_*_manifest.csv"\n'
    'PFX = os.path.basename(_cands[-1])[:-len("_manifest.csv")]\n'
)
for src_name, dst_name in pairs:
    src = open(D + src_name).read()
    # 全局替换
    src = src.replace("r31_20261020_005827", "r32_AUTO")  # 先占位
    src = src.replace("20261019_round31_hole_count", "20261020_round32_hole_count")
    src = src.replace('"r31_*_manifest.csv"', '"r32_*_manifest.csv"')
    src = src.replace("r31_", "r32_")  # 其余字符串（标题/csv 名等）
    src = src.replace("R3.1", "R3.2")
    # 硬编码前缀改为动态探测
    hard = 'PFX = "r32_AUTO"'
    if hard in src:
        src = src.replace(hard, DETECT)
    # fourhs/figs 中 P = ".../wave_eval"（无前缀）+ base 拼接处使用 PFX 的自动成立
    open(D + dst_name, "w").write(src)
    print("派生", dst_name)
print("完成")
