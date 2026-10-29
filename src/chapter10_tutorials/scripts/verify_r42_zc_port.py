# -*- coding: utf-8 -*-
"""R4.2 移植验收：稀疏帧持久化 guard 真值表 + min_waves bypass + PROBECK2 存在。"""
import re, sys
sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
import wave_reconstruction_method_zc as zc

f = zc._should_persist_auto_centers
assert f(1, 3) is False   # 稀疏首帧单中位退化 → 不持久化
assert f(1, 8) is True    # 点数充足即使单中心也持久化
assert f(9, 2) is True    # 网格已建成（≥2）就持久化
assert f(3, 36) is True
src = open("/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction_method_zc.py", encoding="utf-8").read()
assert "probe_metrics = list(probe_metrics_all)" in src          # 门 C bypass
assert "[PROBECK2]" in src and "x.size" in src                   # 构建直证插桩
assert re.search(r"_should_persist_auto_centers\(centers\.shape\[0\],\s*int\(x\.size\)\)", src)
print("verify_r42_zc_port OK")
