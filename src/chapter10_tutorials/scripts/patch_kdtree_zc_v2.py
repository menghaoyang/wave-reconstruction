#!/usr/bin/env python3
"""补丁 v2：ZC 链 kd-tree 移植（正则弹性匹配版）。"""
import re
import shutil

p1 = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction_method_zc.py"
shutil.copy(p1, "/tmp/wave_reconstruction_method_zc.py.bak_kdtree2")
text = open(p1).read()
changed = []

# 1) _build_auto_probe_centers：签名 + import + kdtree 分支 + 返回值
pat_sig = re.compile(
    r"def _build_auto_probe_centers\(x: np\.ndarray, y: np\.ndarray, "
    r"nx: int = 7, ny: int = 7\) -> np\.ndarray:")
text, c = pat_sig.subn(
    'def _build_auto_probe_centers(\n'
    '        x: np.ndarray, y: np.ndarray, nx: int = 7, ny: int = 7,\n'
    '        partition: str = "grid",\n'
    ') -> Tuple[np.ndarray, Optional[np.ndarray]]:', text, count=1)
changed += ["签名"] if c else []

pat_ret1 = re.compile(
    r"if x\.size <= 0 or y\.size <= 0:\n"
    r"([ \t]*)return np\.empty\(\(0, 2\), dtype=float\)")
text, c = pat_ret1.subn(
    r"if x.size <= 0 or y.size <= 0:" + "\n" +
    r"\1return np.empty((0, 2), dtype=float), None", text, count=1)
changed += ["空返回"] if c else []

pat_try = re.compile(
    r"([ \t]*)from wave_reconstruction_method_probe_grid import build_grid_centers\n"
    r"[ \t]*centers = build_grid_centers\(x, y, nx, ny\)")
def repl_try(m):
    ind = m.group(1)
    return (ind + "from wave_reconstruction_method_probe_grid import (\n"
            + ind + "\tbuild_grid_centers,\n"
            + ind + "\tbuild_probe_partition,\n"
            + ind + ")\n"
            + ind + "if str(partition).lower() == \"kdtree\":\n"
            + ind + "\tcenters, boxes = build_probe_partition(x, y, nx, ny)\n"
            + ind + "\treturn centers, boxes\n"
            + ind + "centers = build_grid_centers(x, y, nx, ny)")
text, c = pat_try.subn(repl_try, text, count=1)
changed += ["import+kdtree分支"] if c else []

pat_ret2 = re.compile(
    r"if centers\.size <= 0:\n"
    r"([ \t]*)return np\.array\(\[\[float\(np\.median\(x\)\), float\(np\.median\(y\)\)\]\], dtype=float\)\n"
    r"(?=[ \t]*\n?[ \t]*return centers)")
def repl_ret2(m):
    ind = m.group(1)
    return (ind + "return (np.array([[float(np.median(x)), float(np.median(y))]], dtype=float), None)\n"
            + ind + "return centers, None")
text, c = pat_ret2.subn(repl_ret2, text, count=1)
changed += ["尾返回"] if c else []

# 2) 主函数签名 + centers 构建 + 盒缓存
pat_msig = re.compile(
    r"(zc_probe_grid_ny: int = 7,\n)"
    r"([ \t]*zc_ensemble_enable: bool = True,)")
def repl_msig(m):
    return (m.group(1)
            + "\tzc_probe_partition: str = \"kdtree\",\n"
            + m.group(2))
text, c = pat_msig.subn(repl_msig, text, count=1)
changed += ["主函数签名"] if c else []

pat_build = re.compile(
    r"([ \t]*)centers = _build_auto_probe_centers\(x, y, zc_probe_grid_nx, zc_probe_grid_ny\)\n"
    r"([ \t]*)(if centers\.size <= 0:\n"
    r"[ \t]*centers = np\.array\(\[\[float\(np\.median\(x\)\), float\(np\.median\(y\)\)\]\], dtype=float\)\n"
    r"[ \t]*if isinstance\(zc_series, dict\):\n"
    r"[ \t]*zc_series\[\"auto_centers\"\] = centers\.tolist\(\)\n)")
def repl_build(m):
    ind, tail = m.group(1), m.group(2)
    return (ind + "centers, probe_boxes = _build_auto_probe_centers(\n"
            + ind + "\tx, y, zc_probe_grid_nx, zc_probe_grid_ny,\n"
            + ind + "\tpartition=zc_probe_partition)\n"
            + ind + tail.replace("\n" + ind + "\t", "\n" + ind + "\t")
            + ind + "\tzc_series[\"probe_boxes\"] = probe_boxes\n")
text, c = pat_build.subn(repl_build, text, count=1)
changed += ["centers 构建+盒缓存"] if c else []

# 3) 逐帧聚合：盒归属分支
pat_agg = re.compile(
    r"([ \t]*)for i, \(cx, cy\) in enumerate\(centers\):\n"
    r"([ \t]*)z_probe_sel = None\n"
    r"([ \t]*)for r in probe_r_arr:\n"
    r"([ \t]*mask_probe = \(np\.abs\(x - cx\) <= r\) & \(np\.abs\(y - cy\) <= r\)\n"
    r"[ \t]*if np\.count_nonzero\(mask_probe\) < min_probe:\n"
    r"[ \t]*continue\n"
    r"[ \t]*z_probe = z\[mask_probe\]\n)")
def repl_agg(m):
    ind1, ind2, ind3, ind4 = m.group(1), m.group(2), m.group(3), m.group(4)
    return (
        ind1 + "for i, (cx, cy) in enumerate(centers):\n"
        + ind2 + "z_probe_sel = None\n"
        + ind2 + "if _point_assign is not None:\n"
        + ind3 + "# kdtree 盒归属：每点恰属一盒（不重叠）\n"
        + ind3 + "mask_probe = _point_assign == i\n"
        + ind3 + "if np.count_nonzero(mask_probe) < min_probe:\n"
        + ind4 + "continue\n"
        + ind3 + "z_probe = z[mask_probe]\n"
        + ind2 + "else:\n"
        + ind3 + "for r in probe_r_arr:\n"
        + ind4 + "mask_probe = (np.abs(x - cx) <= r) & (np.abs(y - cy) <= r)\n"
        + ind4 + "if np.count_nonzero(mask_probe) < min_probe:\n"
        + ind4 + "\tcontinue\n"
        + ind4 + "z_probe = z[mask_probe]\n"
        + ind4 + "break\n")
text, c = pat_agg.subn(repl_agg, text, count=1)
changed += ["逐帧盒归属分支"] if c else []

# 4) 盒归属变量准备（_is_sparse 判定之前）
pat_assign = re.compile(
    r"([ \t]*)_is_sparse = z\.size < _sparse_thresh")
def repl_assign(m):
    ind = m.group(1)
    return (
        ind + "_probe_boxes = None\n"
        + ind + "if isinstance(zc_series, dict):\n"
        + ind + "\t_pb = zc_series.get(\"probe_boxes\")\n"
        + ind + "\ttry:\n"
        + ind + "\t\t_pb = np.asarray(_pb, dtype=float) if _pb is not None else None\n"
        + ind + "\texcept Exception:\n"
        + ind + "\t\t_pb = None\n"
        + ind + "\tif _pb is not None and _pb.shape[0] == len(centers):\n"
        + ind + "\t\t_probe_boxes = _pb\n"
        + ind + "_point_assign = (assign_probe_boxes(x, y, _probe_boxes)\n"
        + ind + "\t\t\tif _probe_boxes is not None else None)\n"
        + ind + "_is_sparse = z.size < _sparse_thresh")
text, c = pat_assign.subn(repl_assign, text, count=1)
changed += ["盒归属准备"] if c else []

# 5) import assign_probe_boxes（文件头部 import 区）
pat_imp = re.compile(
    r"(from wave_reconstruction_method_probe_grid import [^\n]*build_grid_centers[^\n]*)\n")
def repl_imp(m):
    return m.group(1) + "\nfrom wave_reconstruction_method_probe_grid import (\n\tbuild_probe_partition,\n\tassign_probe_boxes,\n)"
text, c = pat_imp.subn(repl_imp, text, count=1)
changed += ["头部 import"] if c else []

open(p1, "w").write(text)
print("changed:", changed)
if len(changed) < 6:
    print("⚠ 部分锚点未命中，检查上文")
