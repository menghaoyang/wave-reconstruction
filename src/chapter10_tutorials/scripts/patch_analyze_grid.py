#!/usr/bin/env python3
"""补丁：analyze_grid_enable 参数（默认 False=关闭 16×16 插值网格）。

网格关闭时：
  - 跳过 _analyze_wave（FFT 重构/插值，省 ~10ms/帧）；
  - D 门限退化为原始点数门限（used_gate = len(points_sigzc) ≥ publish_min_used）；
  - E/F/G/H 等网格消费者全部守卫跳过；
  - SIG/ZC/探针序列/梯度（raw 模式）不受影响。
"""
p = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction.py"
text = open(p).read()

# 1) __init__ 参数定义（挂在 publish_soft_used 之后）
anchor1 = '\t\t\t\tself.publish_soft_used = int(rospy.get_param("~publish_soft_used", 10))  # 软发布有效点数\n'
assert anchor1 in text, "anchor1 not found"
add1 = (
    "\t\t\t\t# 16×16 分析网格（FFT 重构+插值）开关：稀疏/任意区域配置下关闭，\n"
    "\t\t\t\t# SIG/ZC/探针/梯度（raw）不依赖网格；D 门限退化为原始点数门限\n"
    "\t\t\t\tself.analyze_grid_enable = bool(rospy.get_param(\"~analyze_grid_enable\", False))\n"
)
if "analyze_grid_enable = bool" not in text:
    text = text.replace(anchor1, anchor1 + add1, 1)
    print("1. __init__ 参数 ✓")

# 2) _analyze_wave 调用块替换
old2 = (
    "\t\t\t\t# C) FFT 重构 + 方向谱 + 波要素\n"
    "\t\t\t\tanalyze_start = time.perf_counter()\n"
    "\t\t\t\tgrid, spectrum, kx, ky, direction_deg, wave_height, wave_height_\nspec, wave_period, peak_kx_cpm, peak_ky_cpm, grid_mean, x_centers, y_centers, gr\nid_stats = self._analyze_wave(points_fft, hs_reference=self.last_sig_hs_m)\n"
    "\t\t\t\tanalyze_ms = (time.perf_counter() - analyze_start) * 1000.0\n"
    "\t\t\t\tres_work, fill_ratio, mean_count, _area, total_pts, used_pts = gr\nid_stats\n"
)
new2 = (
    "\t\t\t\t# C) FFT 重构 + 方向谱 + 波要素（analyze_grid_enable=False 时跳过）\n"
    "\t\t\t\tanalyze_start = time.perf_counter()\n"
    "\t\t\t\tif self.analyze_grid_enable:\n"
    "\t\t\t\t\tgrid, spectrum, kx, ky, direction_deg, wave_height, wave_heig\nht_spec, wave_period, peak_kx_cpm, peak_ky_cpm, grid_mean, x_centers, y_centers, gr\nid_stats = self._analyze_wave(points_fft, hs_reference=self.last_sig_hs_m)\n"
    "\t\t\t\t\tanalyze_ms = (time.perf_counter() - analyze_start) * 1000.0\n"
    "\t\t\t\t\tres_work, fill_ratio, mean_count, _area, total_pts, used_pts = gr\nid_stats\n"
    "\t\t\t\telse:\n"
    "\t\t\t\t\tgrid = None\n"
    "\t\t\t\t\tspectrum = None\n"
    "\t\t\t\t\tx_centers = y_centers = None\n"
    "\t\t\t\t\tdirection_deg = wave_height = wave_period = wave_height_spec = float(\"nan\")\n"
    "\t\t\t\t\tpeak_kx_cpm = peak_ky_cpm = 0.0\n"
    "\t\t\t\t\tanalyze_ms = 0.0\n"
    "\t\t\t\t\ttotal_pts = used_pts = int(count_best)\n"
    "\t\t\t\t\tres_work = fill_ratio = mean_count = _area = 0.0\n"
)
if old2 in text:
    text = text.replace(old2, new2, 1)
    print("2. _analyze_wave 开关 ✓")
else:
    raise SystemExit("anchor2 not found — 中止（文件未被修改）")

open(p, "w").write(text)
print("补丁完成")
