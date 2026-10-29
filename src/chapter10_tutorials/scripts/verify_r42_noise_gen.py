# -*- coding: utf-8 -*-
"""R4.2 生成器噪声模块验收。"""
import sys
import numpy as np
sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
from wave_irregular_publisher_portable import _generate_noise_points as gen

rng = np.random.default_rng(2028)
a = gen(np.random.default_rng(7), 12, "uniform", -3, 3, -3, 3, -1.5, 1.5, 0.2)
assert a.shape == (12, 3) and a.dtype == np.float32
assert (a[:, 0] >= -3).all() and (a[:, 0] <= 3).all()
assert (a[:, 1] >= -3).all() and (a[:, 1] <= 3).all()
assert (a[:, 2] >= -1.5).all() and (a[:, 2] <= 1.5).all()
assert gen(np.random.default_rng(7), 0, "uniform", -3, 3, -3, 3, -1.5, 1.5, 0.2).shape == (0, 3)
b1 = gen(np.random.default_rng(9), 8, "surface", -3, 3, -3, 3, -1.5, 1.5, 0.2,
         surface_fn=lambda x, y: np.full_like(x, 0.7))
assert b1.shape == (8, 3) and (np.abs(b1[:, 2] - 0.7) < 1.0).all()   # 5σ 界
c1 = gen(np.random.default_rng(11), 5, "surface", -3, 3, -3, 3, -1.5, 1.5, 0.2)   # surface_fn=None → uniform z 语义回退
assert c1.shape == (5, 3) and (c1[:, 2] >= -1.5).all() and (c1[:, 2] <= 1.5).all()
assert (gen(np.random.default_rng(7), 12, "uniform", -3, 3, -3, 3, -1.5, 1.5, 0.2) == a).all()  # seed 确定性
src = open("/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_irregular_publisher_portable.py", encoding="utf-8").read()
assert "np.vstack((noise_pts, pts_pub))" in src    # head-K：噪声在前
src_inject = src[src.index("pts_pub = np.vstack((pts_main[front_idx]"):]
assert src_inject.index("noise_pts") < src_inject.index("if rot_enable:")  # 注入在旋转前
print("verify_r42_noise_gen OK")
