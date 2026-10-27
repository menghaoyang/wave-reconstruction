#!/usr/bin/env python3
"""补丁 v3：analyze_grid_enable（默认 False=关闭分析网格）。

按行定位、幂等、可重复执行。改前自动备份到 /tmp。
"""
import shutil

p = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction.py"
shutil.copy(p, "/tmp/wave_reconstruction.py.bak_analyze_grid")
lines = open(p).read().split("\n")


def find(sub, start=0):
    for i in range(start, len(lines)):
        if sub in lines[i]:
            return i
    return -1


changed = []

# 1) __init__ 参数（挂在 publish_soft_used 之后；幂等）
i = find('self.publish_soft_used = int(rospy.get_param("~publish_soft_used"')
if i >= 0 and not any("analyze_grid_enable = bool" in l for l in lines[i:i+4]):
    ind = lines[i][: len(lines[i]) - len(lines[i].lstrip("\t"))]
    lines[i+1:i+1] = [
        ind + '# 16×16 分析网格（FFT 重构+插值）开关：稀疏/任意区域配置下关闭，',
        ind + '# SIG/ZC/探针/梯度（raw）不依赖网格；D 门限退化为原始点数门限',
        ind + 'self.analyze_grid_enable = bool(rospy.get_param("~analyze_grid_enable", False))',
    ]
    changed.append("__init__ 参数")

# 2) D 门限：网格关闭时 fill/mean 用通过值替代，仅按原始点数判
i = find("used_gate = used_pts if analyze_grid_enable")
if i >= 0 and not any("fill_ratio = 1.0" in l for l in lines[i:i+4]):
    ind = lines[i][: len(lines[i]) - len(lines[i].lstrip("\t"))]
    lines[i+1:i+1] = [
        ind + "if not self.analyze_grid_enable:",
        ind + "\tfill_ratio = 1.0",
        ind + "\tmean_count = 999.0",
    ]
    changed.append("D 门限替代")

# 3) _analyze_wave 开关（3 行 → if/else 13 行）
i = find("self._analyze_wave(points_fft")
if i >= 0 and "analyze_grid_enable:" not in lines[i]:
    ind = lines[i][: len(lines[i]) - len(lines[i].lstrip("\t"))]
    call_line, ms_line, unpack_line = lines[i], lines[i+1], lines[i+2]
    assert "analyze_ms" in ms_line and "res_work" in unpack_line
    blk = [
        ind + "if self.analyze_grid_enable:",
        ind + "\t" + call_line,
        ind + "\t" + ms_line,
        ind + "\t" + unpack_line,
        ind + "else:",
        ind + "\tgrid = None",
        ind + "\tspectrum = None",
        ind + "\tx_centers = y_centers = None",
        ind + '\tdirection_deg = wave_height = wave_period = wave_height_spec = float("nan")',
        ind + "\tpeak_kx_cpm = peak_ky_cpm = 0.0",
        ind + "\tanalyze_ms = 0.0",
        ind + "\ttotal_pts = used_pts = int(count_best)",
        ind + "\tres_work = fill_ratio = mean_count = _area = 0.0",
        ind + "\tgrid_stats = (0.0, 0.0, 0.0, 0.0, float(total_pts), float(used_pts))",
    ]
    lines[i:i+3] = blk
    changed.append("_analyze_wave 开关")

# 4) E/F 块守卫
i = find("if self.compute_wave_params:")
if i >= 0 and "analyze_grid_enable" not in lines[i]:
    lines[i] = lines[i].replace("if self.compute_wave_params:",
                                "if self.compute_wave_params and self.analyze_grid_enable:")
    changed.append("E/F 守卫")

# 5) G 块守卫
i = find("if self.publish_wave_model:")
if i >= 0 and "analyze_grid_enable" not in lines[i]:
    lines[i] = lines[i].replace("if self.publish_wave_model:",
                                "if self.publish_wave_model and self.analyze_grid_enable:")
    changed.append("G 守卫")

# 6) H 块守卫（两处）
for sub in ("if self.publish_reconstructed_marker:",
            "if self.publish_reconstructed_cloud:"):
    i = find(sub)
    if i >= 0 and "analyze_grid_enable" not in lines[i]:
        lines[i] = lines[i].replace(sub, sub[:-1] + " and self.analyze_grid_enable:")
        changed.append("H 守卫:" + sub[3:20])

open(p, "w").write("\n".join(lines))
print("changed:", changed)
