#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""kd-tree 探针分区移植 ZC 链：最终补丁 v4（原子写入，全断言通过才落盘）。"""
import shutil, sys

P = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction_method_zc.py"
src = open(P).read()
orig = src
n = 0

def rep(anchor, new, tag):
    global src, n
    assert src.count(anchor) == 1, "锚点[%s]命中 %d 次" % (tag, src.count(anchor))
    src = src.replace(anchor, new, 1)
    n += 1
    print("OK", tag)

# ── 1. 模块头部 try-import ──
rep(
    "from numpy.lib.stride_tricks import as_strided\n",
    "from numpy.lib.stride_tricks import as_strided\n"
    "try:\n"
    "\tfrom wave_reconstruction_method_probe_grid import build_probe_partition, assign_probe_boxes\n"
    "except Exception:\n"
    "\tbuild_probe_partition = None\n"
    "\tassign_probe_boxes = None\n",
    "头部import",
)

# ── 2. _build_auto_probe_centers：kdtree 分支 ──
rep(
    "\ttry:\n"
    "\t\tfrom wave_reconstruction_method_probe_grid import build_grid_centers\n"
    "\t\tcenters = build_grid_centers(x, y, nx, ny)\n",
    "\ttry:\n"
    "\t\tif partition == \"kdtree\" and build_probe_partition is not None:\n"
    "\t\t\treturn build_probe_partition(x, y, nx, ny)\n"
    "\t\tfrom wave_reconstruction_method_probe_grid import build_grid_centers\n"
    "\t\tcenters = build_grid_centers(x, y, nx, ny)\n",
    "kdtree分支",
)

# ── 3. 空返回改元组（函数内，2 行锚点保唯一）──
rep(
    "\tif x.size <= 0 or y.size <= 0:\n"
    "\t\treturn np.empty((0, 2), dtype=float)\n",
    "\tif x.size <= 0 or y.size <= 0:\n"
    "\t\treturn np.empty((0, 2), dtype=float), None\n",
    "空返回",
)

# ── 4. 小样本返回改元组 ──
rep(
    "\tif x.size < 8 or y.size < 8:\n"
    "\t\treturn np.array([[float(np.median(x)), float(np.median(y))]], dtype=float)\n",
    "\tif x.size < 8 or y.size < 8:\n"
    "\t\treturn np.array([[float(np.median(x)), float(np.median(y))]], dtype=float), None\n",
    "小样本返回",
)

# ── 5. 尾返回改元组 ──
rep(
    "\tif centers.size <= 0:\n"
    "\t\treturn np.array([[float(np.median(x)), float(np.median(y))]], dtype=float)\n"
    "\treturn centers\n",
    "\tif centers.size <= 0:\n"
    "\t\treturn np.array([[float(np.median(x)), float(np.median(y))]], dtype=float), None\n"
    "\treturn centers, None\n",
    "尾返回",
)

# ── 6. 主函数签名 ──
rep(
    "\tzc_probe_grid_ny: int = 7,\n",
    "\tzc_probe_grid_ny: int = 7,\n"
    "\tzc_probe_partition: str = \"kdtree\",\n",
    "主函数签名",
)

# ── 7. centers 构建：解包 + 盒缓存 ──
rep(
    "\t\t\tcenters = _build_auto_probe_centers(x, y, zc_probe_grid_nx, zc_probe_grid_ny)\n"
    "\t\t\tif centers.size <= 0:\n"
    "\t\t\t\tcenters = np.array([[float(np.median(x)), float(np.median(y))]], dtype=float)\n"
    "\t\t\tif isinstance(zc_series, dict):\n"
    "\t\t\t\tzc_series[\"auto_centers\"] = centers.tolist()\n",
    "\t\t\tcenters, _probe_boxes = _build_auto_probe_centers(x, y, zc_probe_grid_nx, zc_probe_grid_ny, partition=zc_probe_partition)\n"
    "\t\t\tif centers.size <= 0:\n"
    "\t\t\t\tcenters = np.array([[float(np.median(x)), float(np.median(y))]], dtype=float)\n"
    "\t\tif isinstance(zc_series, dict):\n"
    "\t\t\tzc_series[\"auto_centers\"] = centers.tolist()\n"
    "\t\t\tif _probe_boxes is not None:\n"
    "\t\t\t\tzc_series[\"probe_boxes\"] = np.asarray(_probe_boxes, dtype=float).tolist()\n",
    "centers构建+盒缓存",
)

# ── 8. 逐帧盒归属 ──
old_loop = (
    "\t\tfor i, (cx, cy) in enumerate(centers):\n"
    "\t\t\tz_probe_sel = None\n"
    "\t\t\tfor r in probe_r_arr:\n"
    "\t\t\t\tmask_probe = (np.abs(x - cx) <= r) & (np.abs(y - cy) <= r)\n"
    "\t\t\t\tif np.count_nonzero(mask_probe) < min_probe:\n"
    "\t\t\t\t\tcontinue\n"
    "\t\t\t\tz_probe = z[mask_probe]\n"
    "\t\t\t\tif series_mode == \"mean\":\n"
    "\t\t\t\t\tz_probe_sel = float(np.mean(z_probe))\n"
    "\t\t\t\telse:\n"
    "\t\t\t\t\tz_probe_sel = float(np.median(z_probe))\n"
    "\t\t\t\tbreak\n"
)
new_loop = (
    "\t\t# kd-tree 盒归属：点按所属探针矩形直接分配（无重叠、全覆盖点云区域）\n"
    "\t\t_pt_assign = None\n"
    "\t\tif assign_probe_boxes is not None and isinstance(zc_series, dict):\n"
    "\t\t\t_boxes_use = zc_series.get(\"probe_boxes\")\n"
    "\t\t\tif _boxes_use is not None:\n"
    "\t\t\t\ttry:\n"
    "\t\t\t\t\t_pt_assign = assign_probe_boxes(x, y, np.asarray(_boxes_use, dtype=float))\n"
    "\t\t\t\texcept Exception:\n"
    "\t\t\t\t\t_pt_assign = None\n"
    "\t\tfor i, (cx, cy) in enumerate(centers):\n"
    "\t\t\tz_probe_sel = None\n"
    "\t\t\tif _pt_assign is not None:\n"
    "\t\t\t\tmask_probe = _pt_assign == i\n"
    "\t\t\t\tif np.count_nonzero(mask_probe) >= min_probe:\n"
    "\t\t\t\t\tz_probe = z[mask_probe]\n"
    "\t\t\t\t\tz_probe_sel = float(np.mean(z_probe) if series_mode == \"mean\" else np.median(z_probe))\n"
    "\t\t\telse:\n"
    "\t\t\t\tfor r in probe_r_arr:\n"
    "\t\t\t\t\tmask_probe = (np.abs(x - cx) <= r) & (np.abs(y - cy) <= r)\n"
    "\t\t\t\t\tif np.count_nonzero(mask_probe) < min_probe:\n"
    "\t\t\t\t\t\tcontinue\n"
    "\t\t\t\t\tz_probe = z[mask_probe]\n"
    "\t\t\t\t\tif series_mode == \"mean\":\n"
    "\t\t\t\t\t\tz_probe_sel = float(np.mean(z_probe))\n"
    "\t\t\t\t\telse:\n"
    "\t\t\t\t\t\tz_probe_sel = float(np.median(z_probe))\n"
    "\t\t\t\t\tbreak\n"
)
rep(old_loop, new_loop, "逐帧盒归属")

shutil.copy(P, "/tmp/wave_reconstruction_method_zc.py.bak_kdtree4")
open(P, "w").write(src)
print("共 %d 处修改，已原子写入" % n)
