# -*- coding: utf-8 -*-
"""R4.2 生成器噪声模块验收。"""
import sys
import numpy as np
sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
from wave_irregular_publisher_portable import (
    _generate_above_surface_noise as gen_above,
    _generate_noise_points as gen,
)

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

surface = lambda x, y: 0.2 * x - 0.1 * y
above_args = (-3.0, 3.0, -3.0, 3.0, surface, 0.5, 1.0)
isolated = gen_above(np.random.default_rng(101), 48, *above_args,
                     layout="isolated", cluster_count=3, cluster_spread_xy=(0.1, 0.1))
isolated_repeat = gen_above(np.random.default_rng(101), 48, *above_args,
                            layout="isolated", cluster_count=3, cluster_spread_xy=(0.1, 0.1))
clustered = gen_above(np.random.default_rng(101), 48, *above_args,
                      layout="clustered", cluster_count=3, cluster_spread_xy=(0.1, 0.1))
assert isolated.shape == clustered.shape == (48, 3)
assert isolated.dtype == clustered.dtype == np.float32
assert np.array_equal(isolated, isolated_repeat)  # wave seed 不受噪点 RNG 影响；噪点流可复现
for cloud in (isolated, clustered):
    assert (cloud[:, 0] >= -3.0).all() and (cloud[:, 0] <= 3.0).all()
    assert (cloud[:, 1] >= -3.0).all() and (cloud[:, 1] <= 3.0).all()
    assert (cloud[:, 2] > surface(cloud[:, 0], cloud[:, 1])).all()
empty_above = gen_above(np.random.default_rng(101), 0, *above_args,
                        layout="clustered", cluster_count=3, cluster_spread_xy=(0.1, 0.1))
assert empty_above.shape == (0, 3)

def mean_nearest_xy_distance(points):
    xy = points[:, :2].astype(float)
    delta = xy[:, None, :] - xy[None, :, :]
    distances = np.sqrt(np.sum(delta * delta, axis=2))
    np.fill_diagonal(distances, np.inf)
    return float(np.mean(np.min(distances, axis=1)))

assert mean_nearest_xy_distance(clustered) < 0.35 * mean_nearest_xy_distance(isolated)
src = open("/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_irregular_publisher_portable.py", encoding="utf-8").read()
assert "np.vstack((noise_pts, pts_pub))" in src    # head-K：噪声在前
src_inject = src[src.index("pts_pub = np.vstack((pts_main[front_idx]"):]
assert src_inject.index("noise_pts") < src_inject.index("if rot_enable:")  # 注入在旋转前
assert 'rospy.get_param("~noise_layout", "isolated")' in src
assert 'rospy.get_param("~noise_offset_min_hs", 0.25)' in src
assert 'rospy.get_param("~noise_offset_max_hs", 1.0)' in src
assert 'noise_mode == "above_surface"' in src_inject
assert "_generate_above_surface_noise(" in src_inject
assert "noise_offset_min_hs * hs_now" in src_inject
assert "noise_offset_max_hs * hs_now" in src_inject

import xml.etree.ElementTree as ET
launch = ET.parse("/home/ouc/catkin_ws/src/chapter10_tutorials/launch/wave_gen_local_r210.launch")
arg_names = {arg.get("name") for arg in launch.findall("./arg")}
assert {"noise_layout", "noise_offset_min_hs", "noise_offset_max_hs",
    "noise_cluster_count", "noise_cluster_spread_xy"} <= arg_names
node = launch.find("./node[@type='wave_irregular_publisher_portable.py']")
param_names = {param.get("name") for param in node.findall("./param")}
assert {"noise_layout", "noise_offset_min_hs", "noise_offset_max_hs",
    "noise_cluster_count", "noise_cluster_spread_xy"} <= param_names
print("verify_r42_noise_gen OK")
