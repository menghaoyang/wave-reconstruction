#!/usr/bin/env python3
"""补丁 2：update_probe_grid 增加 partition 参数（kdtree 盒归属聚合）。"""
p = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction_method_probe_grid.py"
text = open(p).read()

T = "\t"
# 1) 签名加 partition
old = (T + "radius_m: float,\n" + T + "min_points: int,")
assert text.count(old) == 1, f"sig count={text.count(old)}"
new = (T + "radius_m: float,\n" + T + 'partition: str = "kdtree",\n' + T + "min_points: int,")
text = text.replace(old, new, 1)

# 2) centers 构建：kdtree 分支
old2 = (T + "centers = state.get(\"centers\")\n"
        + T + "if centers is None or len(centers) == 0:\n"
        + T + T + "centers = build_grid_centers(x, y, nx, ny)\n"
        + T + T + "state[\"centers\"] = centers")
assert text.count(old2) == 1, f"centers count={text.count(old2)}"
new2 = (T + "centers = state.get(\"centers\")\n"
        + T + "if centers is None or len(centers) == 0:\n"
        + T + T + "if str(partition).lower() == \"kdtree\":\n"
        + T + T + T + "centers, boxes = build_probe_partition(x, y, nx, ny)\n"
        + T + T + T + "state[\"boxes\"] = boxes\n"
        + T + T + "else:\n"
        + T + T + T + "centers = build_grid_centers(x, y, nx, ny)\n"
        + T + T + "state[\"centers\"] = centers")
text = text.replace(old2, new2, 1)

# 3) 聚合：kdtree 盒归属分支
old3 = (T + "r = max(0.25, float(radius_m))\n"
        + T + "min_pts = max(1, int(min_points))\n"
        + T + "use_mean = str(series_mode).lower() == \"mean\"\n"
        + T + "for i in range(centers.shape[0]):\n"
        + T + T + "cx, cy = centers[i, 0], centers[i, 1]\n"
        + T + T + "m = (np.abs(x - cx) <= r) & (np.abs(y - cy) <= r)\n"
        + T + T + "if np.count_nonzero(m) < min_pts:\n"
        + T + T + T + "continue\n"
        + T + T + "z_probe = z[m]\n"
        + T + T + "z_val = float(np.mean(z_probe)) if use_mean else float(np.median(z_probe))\n"
        + T + T + "if np.isfinite(z_val):\n"
        + T + T + T + "series_list[i].append((t_now, z_val))")
assert text.count(old3) == 1, f"agg count={text.count(old3)}"
new3 = (T + "min_pts = max(1, int(min_points))\n"
        + T + "use_mean = str(series_mode).lower() == \"mean\"\n"
        + T + "boxes = state.get(\"boxes\") if str(partition).lower() == \"kdtree\" else None\n"
        + T + "assign = assign_probe_boxes(x, y, boxes) if boxes is not None else None\n"
        + T + "for i in range(centers.shape[0]):\n"
        + T + T + "if assign is not None:\n"
        + T + T + T + "m = assign == i\n"
        + T + T + "else:\n"
        + T + T + T + "cx, cy = centers[i, 0], centers[i, 1]\n"
        + T + T + T + "m = (np.abs(x - cx) <= r) & (np.abs(y - cy) <= r)\n"
        + T + T + "if np.count_nonzero(m) < min_pts:\n"
        + T + T + T + "continue\n"
        + T + T + "z_probe = z[m]\n"
        + T + T + "z_val = float(np.mean(z_probe)) if use_mean else float(np.median(z_probe))\n"
        + T + T + "if np.isfinite(z_val):\n"
        + T + T + T + "series_list[i].append((t_now, z_val))")
text = text.replace(old3, new3, 1)

open(p, "w").write(text)
print("补丁 2 完成：partition 参数 + kdtree 分支")
