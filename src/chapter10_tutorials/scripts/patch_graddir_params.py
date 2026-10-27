#!/usr/bin/env python3
"""一次性补丁：在 wave_reconstruction.py 的 __init__ 补回
grad_dir_use_raw / grad_dir_nb_radius 参数定义（位置：grad_dir_period 之后）。"""
p = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction.py"
text = open(p).read()

if "grad_dir_use_raw = bool" in text:
    print("已存在，跳过")
    raise SystemExit(0)

anchor = "\t\tself.grad_dir_period = float(rospy.get_param(\"~grad_dir_period\", 5.0))\n"
assert anchor in text, "anchor not found"
add = (
    "\t\t# 原始点云梯度（2026-10-19）：绕开插值网格，逐点邻域平面拟合。\n"
    "\t\t# R2.10 离线验证：9m 域 45° 真值误差 ≤0.02°（在线网格法冻结 0~1°）\n"
    "\t\tself.grad_dir_use_raw = bool(rospy.get_param(\"~grad_dir_use_raw\", True))\n"
    "\t\tself.grad_dir_nb_radius = float(rospy.get_param(\"~grad_dir_nb_radius\", 1.5))\n"
)
text = text.replace(anchor, anchor + add, 1)
open(p, "w").write(text)
print("参数定义已插入")
