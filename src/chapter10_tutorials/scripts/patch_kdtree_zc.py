#!/usr/bin/env python3
"""补丁：ZC 链探针分区切换 kdtree（自动无重叠填满任意点云区域）。

1. method_zc._build_auto_probe_centers 增加 partition 参数（kdtree→
   build_probe_partition，返回 (centers, boxes)）；
2. 主函数缓存 zc_series["probe_boxes"]；
3. 逐帧聚合：boxes 存在时按盒归属（首含矩形）取点，非重叠；
4. wave_reconstruction.py：zc_probe_partition 参数（默认 kdtree）透传。
"""
import shutil

p1 = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction_method_zc.py"
shutil.copy(p1, "/tmp/wave_reconstruction_method_zc.py.bak_kdtree")
text = open(p1).read()
n_changed = 0

# 1) import 扩展
old = "                from wave_reconstruction_method_probe_grid import build_grid_centers\n                centers = build_grid_centers(x, y, nx, ny)"
new = ("                from wave_reconstruction_method_probe_grid import (\n"
       "                        build_grid_centers,\n"
       "                        build_probe_partition,\n"
       "                )\n"
       "                if str(partition).lower() == \"kdtree\":\n"
       "                        centers, boxes = build_probe_partition(x, y, nx, ny)\n"
       "                        return centers, boxes\n"
       "                centers = build_grid_centers(x, y, nx, ny)")
if old in text:
    text = text.replace(old, new, 1); n_changed += 1
else:
    print("⚠ import 锚点未命中")

# 2) _build_auto_probe_centers 签名与返回
old = 'def _build_auto_probe_centers(x: np.ndarray, y: np.ndarray, nx: int = 7, ny: int = 7) -> np.ndarray:'
new = 'def _build_auto_probe_centers(\n        x: np.ndarray, y: np.ndarray, nx: int = 7, ny: int = 7,\n        partition: str = "grid",\n) -> Tuple[np.ndarray, Optional[np.ndarray]]:'
if old in text:
    text = text.replace(old, new, 1); n_changed += 1
else:
    print("⚠ centers 签名锚点未命中")

# 3) 其余 return centers → return (centers, None)（函数内 3 处）
n3 = text.count("                return np.empty((0, 2), dtype=float)\n") + \
     text.count("                return np.array([[float(np.median(x)), float(np.median(y))]], dtype=float)\n") + \
     text.count("        if centers.size <= 0:\n                return np.array([[float(np.median(x)), float(np.median(y))]], dtype=float)\n")
text = text.replace(
    "        if x.size <= 0 or y.size <= 0:\n                return np.empty((0, 2), dtype=float)",
    "        if x.size <= 0 or y.size <= 0:\n                return np.empty((0, 2), dtype=float), None", 1)
text = text.replace(
    "                return np.array([[float(np.median(x)), float(np.median(y))]], dtype=float)\n        try:",
    "                return (np.array([[float(np.median(x)), float(np.median(y))]], dtype=float), None)\n        try:", 1)
text = text.replace(
    "        if centers.size <= 0:\n                return np.array([[float(np.median(x)), float(np.median(y))]], dtype=float)\n        return centers",
    "        if centers.size <= 0:\n                return (np.array([[float(np.median(x)), float(np.median(y))]], dtype=float), None)\n        return centers, None", 1)
n_changed += 1

# 4) 主函数：签名加 zc_probe_partition
old = "        zc_probe_grid_nx: int = 7,\n        zc_probe_grid_ny: int = 7,\n        zc_ensemble_enable: bool = True,"
new = "        zc_probe_grid_nx: int = 7,\n        zc_probe_grid_ny: int = 7,\n        zc_probe_partition: str = \"kdtree\",\n        zc_ensemble_enable: bool = True,"
if old in text:
    text = text.replace(old, new, 1); n_changed += 1
else:
    print("⚠ 主函数签名锚点未命中")

# 5) 主函数：构建 centers 处
old = "                else:\n                        centers = _build_auto_probe_centers(x, y, zc_probe_grid_nx, zc_probe_grid_ny)\n                        if centers.size <= 0:\n                                centers = np.array([[float(np.median(x)), float(np.median(y))]], dtype=float)\n                        if isinstance(zc_series, dict):\n                                zc_series[\"auto_centers\"] = centers.tolist()"
new = ("                else:\n"
       "                        centers, probe_boxes = _build_auto_probe_centers(\n"
       "                                x, y, zc_probe_grid_nx, zc_probe_grid_ny,\n"
       "                                partition=zc_probe_partition)\n"
       "                        if centers.size <= 0:\n"
       "                                centers = np.array([[float(np.median(x)), float(np.median(y))]], dtype=float)\n"
       "                        if isinstance(zc_series, dict):\n"
       "                                zc_series[\"auto_centers\"] = centers.tolist()\n"
       "                                zc_series[\"probe_boxes\"] = probe_boxes")
if old in text:
    text = text.replace(old, new, 1); n_changed += 1
else:
    print("⚠ centers 构建锚点未命中")

open(p1, "w").write(text)
print(f"method_zc.py: {n_changed} 处修改")

# 6) 逐帧聚合：boxes 盒归属分支
text = open(p1).read()
old = ("        probe_updated = [False] * len(probe_series)\n"
       "        if not _is_sparse:\n"
       "                # 正常密度：逐探针中心按半径递增采样\n"
       "                for i, (cx, cy) in enumerate(centers):\n"
       "                        z_probe_sel = None\n"
       "                        for r in probe_r_arr:\n"
       "                                mask_probe = (np.abs(x - cx) <= r) & (np.abs(y - cy) <= r)\n"
       "                                if np.count_nonzero(mask_probe) < min_probe:\n"
       "                                        continue\n"
       "                                z_probe = z[mask_probe]\n")
new = ("        probe_updated = [False] * len(probe_series)\n"
       "        _probe_boxes = None\n"
       "        if isinstance(zc_series, dict):\n"
       "                _pb = zc_series.get(\"probe_boxes\")\n"
       "                try:\n"
       "                        _pb = np.asarray(_pb, dtype=float) if _pb is not None else None\n"
       "                except Exception:\n"
       "                        _pb = None\n"
       "                if _pb is not None and _pb.shape[0] == len(centers):\n"
       "                        _probe_boxes = _pb\n"
       "        _point_assign = None\n"
       "        if _probe_boxes is not None and not _is_sparse:\n"
       "                _point_assign = assign_probe_boxes(x, y, _probe_boxes)\n"
       "        probe_updated = [False] * len(probe_series)\n"
       "        if not _is_sparse:\n"
       "                # 正常密度：逐探针中心按半径递增采样\n"
       "                for i, (cx, cy) in enumerate(centers):\n"
       "                        z_probe_sel = None\n"
       "                        if _point_assign is not None:\n"
       "                                # kdtree 盒归属：每点恰属一盒（不重叠）\n"
       "                                mask_probe = _point_assign == i\n"
       "                                if np.count_nonzero(mask_probe) < min_probe:\n"
       "                                        continue\n"
       "                                z_probe = z[mask_probe]\n"
       "                        else:\n"
       "                                for r in probe_r_arr:\n"
       "                                        mask_probe = (np.abs(x - cx) <= r) & (np.abs(y - cy) <= r)\n"
       "                                        if np.count_nonzero(mask_probe) < min_probe:\n"
       "                                                continue\n"
       "                                        z_probe = z[mask_probe]\n"
       "                                        break\n"
       "                        if z_probe_sel is not None and np.isfinite(z_probe_sel):\n"
       "                                probe_series[i].append((t_now, z_probe_sel))\n"
       "                                probe_updated[i] = True")
if old in text:
    text = text.replace(old, new, 1)
    open(p1, "w").write(text)
    print("6. 逐帧聚合盒归属分支 ✓")
else:
    print("⚠ 逐帧聚合锚点未命中")
