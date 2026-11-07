"""点云预处理与最佳帧选择模块。

包含基于 ROS tf 的姿态反补偿、固定倾角旋转、预过滤，以及按秒择优帧选择器。
"""

from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, Optional, Set, Tuple

import numpy as np
import rospy

from wave_pose_tf import attitude_compensation_matrix, fixed_tilt_matrix

try:
	from scipy.spatial import cKDTree as _KDTree
	_HAS_SCIPY = True
except ImportError:
	_HAS_SCIPY = False


@dataclass
class PrefilterDirtyConfig:
	"""按脏污分数决定是否开启预过滤/MAD 的配置。"""

	enable: bool = True
	tail_mad_k: float = 3.5
	grid_size_m: float = 0.75
	tail_ratio_score_min: float = 0.003
	tail_ratio_score_max: float = 0.015
	connected_ratio_score_min: float = 0.25
	connected_ratio_score_max: float = 0.55
	persistence_score_min: float = 0.2
	persistence_score_max: float = 0.6
	filter_score_threshold: float = 0.35
	mad_score_threshold: float = 0.65
	history_size: int = 2


class PrefilterDecisionState:
	"""缓存高尾栅格历史，用于跨帧判脏。"""

	def __init__(self, history_size: int = 2) -> None:
		self.tail_history: Deque[Set[Tuple[int, int]]] = deque(maxlen=max(1, int(history_size)))
		self.last_dirty_score = 0.0
		self.last_tail_ratio = 0.0
		self.last_connected_ratio = 1.0
		self.last_persistence = 1.0
		self.last_mode = "disabled"

	def resize(self, history_size: int) -> None:
		new_size = max(1, int(history_size))
		if self.tail_history.maxlen == new_size:
			return
		self.tail_history = deque(self.tail_history, maxlen=new_size)


def _clip01(value: float) -> float:
	return min(1.0, max(0.0, float(value)))


def _score_between(value: float, low: float, high: float) -> float:
	if high <= low:
		return 1.0 if value >= high else 0.0
	return _clip01((float(value) - float(low)) / (float(high) - float(low)))


def _tail_cells(points: np.ndarray, mask_tail: np.ndarray, grid_size_m: float) -> Set[Tuple[int, int]]:
	if points is None or points.size == 0 or mask_tail.size == 0 or (not np.any(mask_tail)):
		return set()
	cell = max(1e-6, float(grid_size_m))
	xy = np.asarray(points[mask_tail, :2], dtype=float)
	ix = np.floor(xy[:, 0] / cell).astype(int)
	iy = np.floor(xy[:, 1] / cell).astype(int)
	return set(zip(ix.tolist(), iy.tolist()))


def _largest_connected_component(cells: Set[Tuple[int, int]]) -> int:
	if not cells:
		return 0
	remaining = set(cells)
	best = 0
	neighbors = [
		(-1, -1), (-1, 0), (-1, 1),
		(0, -1),           (0, 1),
		(1, -1),  (1, 0),  (1, 1),
	]
	while remaining:
		start = remaining.pop()
		stack = [start]
		size = 1
		while stack:
			cx, cy = stack.pop()
			for dx, dy in neighbors:
				nb = (cx + dx, cy + dy)
				if nb in remaining:
					remaining.remove(nb)
					stack.append(nb)
					size += 1
		if size > best:
			best = size
	return best


def _tail_persistence(current_cells: Set[Tuple[int, int]], history: Deque[Set[Tuple[int, int]]]) -> float:
	if not current_cells:
		return 1.0
	if not history:
		return 1.0
	den = float(max(1, len(current_cells)))
	overlaps = [len(current_cells & prev) / den for prev in history if prev]
	if not overlaps:
		return 0.0
	return float(np.mean(np.asarray(overlaps, dtype=float)))


def _compute_dirty_metrics(
	points_in: np.ndarray,
	dirty_cfg: PrefilterDirtyConfig,
	dirty_state: Optional[PrefilterDecisionState],
) -> Tuple[float, float, float, float, Set[Tuple[int, int]]]:
	z_vals = np.asarray(points_in[:, 2], dtype=float)
	med = float(np.median(z_vals))
	mad = float(np.median(np.abs(z_vals - med)) + 1e-9)
	z_high = med + float(dirty_cfg.tail_mad_k) * 1.4826 * mad
	mask_tail = z_vals > z_high
	tail_ratio = float(np.mean(mask_tail.astype(np.float32))) if mask_tail.size > 0 else 0.0
	tail_cells = _tail_cells(points_in, mask_tail, dirty_cfg.grid_size_m)
	connected_ratio = 1.0
	if tail_cells:
		connected_ratio = float(_largest_connected_component(tail_cells)) / float(len(tail_cells))
	persistence = _tail_persistence(tail_cells, dirty_state.tail_history) if dirty_state is not None else 1.0
	s_tail = _score_between(tail_ratio, dirty_cfg.tail_ratio_score_min, dirty_cfg.tail_ratio_score_max)
	s_iso = 1.0 - _score_between(
		connected_ratio,
		dirty_cfg.connected_ratio_score_min,
		dirty_cfg.connected_ratio_score_max,
	)
	s_temp = 1.0 - _score_between(
		persistence,
		dirty_cfg.persistence_score_min,
		dirty_cfg.persistence_score_max,
	)
	dirty_score = _clip01(0.45 * s_tail + 0.35 * s_iso + 0.20 * s_temp)
	return dirty_score, tail_ratio, connected_ratio, persistence, tail_cells


def _rotate_y(points: np.ndarray, degrees: float) -> np.ndarray:
	"""绕 Y 轴旋转（由 ROS tf.transformations 生成旋转矩阵）。"""
	if points.size == 0:
		return points
	return _apply_fixed_rotation_matrix(points, fixed_tilt_matrix(degrees))


def _apply_fixed_rotation_matrix(points: np.ndarray, rot_matrix: np.ndarray) -> np.ndarray:
	"""应用固定倾角旋转矩阵（列向量约定 p' = R p），保持输入 dtype。"""
	if points.size == 0:
		return points
	matrix = np.asarray(rot_matrix, dtype=points.dtype)
	return (points @ matrix.T).astype(points.dtype, copy=False)


def build_rotation_compensation_matrix(rot_angles_deg: np.ndarray) -> np.ndarray:
	"""根据 roll/pitch（度）构建姿态反补偿矩阵，yaw 仅记录不参与补偿。"""
	return attitude_compensation_matrix(rot_angles_deg)


def _apply_rotation_compensation(points: np.ndarray, rot_angles_deg: np.ndarray) -> np.ndarray:
	"""对点云应用姿态反补偿（发布端为 Rz*Ry*Rx）。"""
	if points.size == 0:
		return points
	R = build_rotation_compensation_matrix(rot_angles_deg)
	# 发布端应用的是 pts @ R.T，因此补偿应乘以 R
	return (points @ R).astype(np.float32)


def _apply_rotation_compensation_matrix(points: np.ndarray, rot_comp_matrix: np.ndarray) -> np.ndarray:
	"""对点云应用已缓存的姿态反补偿矩阵。"""
	if points.size == 0:
		return points
	return (points @ rot_comp_matrix).astype(np.float32)


def _split_x_band_masks(points: np.ndarray, n_bands: int = 3) -> Tuple[np.ndarray, ...]:
	"""按 x 轴范围等宽分带。"""
	if points is None or points.size == 0:
		return tuple()
	x = np.asarray(points[:, 0], dtype=float)
	if x.size == 0:
		return tuple()
	x_min = float(np.min(x))
	x_max = float(np.max(x))
	if (not np.isfinite(x_min)) or (not np.isfinite(x_max)):
		return tuple()
	if x_max - x_min <= 1e-6:
		return (np.ones(x.shape[0], dtype=bool),)
	edges = np.linspace(x_min, x_max, max(2, int(n_bands) + 1), dtype=float)
	masks = []
	for idx in range(edges.size - 1):
		left = edges[idx]
		right = edges[idx + 1]
		if idx == edges.size - 2:
			mask = (x >= left) & (x <= right)
		else:
			mask = (x >= left) & (x < right)
		masks.append(mask)
	return tuple(masks)


def _prefilter_high_tail_by_x_bands(
	points_in: np.ndarray,
	prefilter_high: float,
	prefilter_fallback_enable: bool,
	return_keep_indices: bool = False,
	):
	"""按 x 三段分别做高 z 尾部裁剪。"""
	if points_in is None or points_in.size == 0:
		if return_keep_indices:
			return points_in, np.zeros((0,), dtype=np.int64)
		return points_in
	keep_mask = np.zeros(points_in.shape[0], dtype=bool)
	for band_mask in _split_x_band_masks(points_in, n_bands=3):
		if band_mask.size == 0 or (not np.any(band_mask)):
			continue
		z_band = np.asarray(points_in[band_mask, 2], dtype=float)
		high = float(np.percentile(z_band, prefilter_high))
		band_keep = z_band <= high
		if (not np.any(band_keep)) and prefilter_fallback_enable:
			high = float(np.percentile(z_band, 99.5))
			band_keep = z_band <= high
		if not np.any(band_keep):
			continue
		band_indices = np.flatnonzero(band_mask)
		keep_mask[band_indices[band_keep]] = True
	if not np.any(keep_mask):
		if return_keep_indices:
			return None, np.zeros((0,), dtype=np.int64)
		return None
	indices = np.flatnonzero(keep_mask).astype(np.int64)
	filtered = points_in[indices]
	if return_keep_indices:
		return filtered, indices
	return filtered


def _local_median_surface(points: np.ndarray) -> np.ndarray:
	"""基于 x 三段的中位数构造局部中位面（沿 x 分段线性插值）。"""
	if points is None or points.size == 0:
		return np.array([], dtype=float)
	x = np.asarray(points[:, 0], dtype=float)
	z = np.asarray(points[:, 2], dtype=float)
	centers = []
	medians = []
	for band_mask in _split_x_band_masks(points, n_bands=3):
		if band_mask.size == 0 or (not np.any(band_mask)):
			continue
		x_band = x[band_mask]
		z_band = z[band_mask]
		centers.append(float(np.median(x_band)))
		medians.append(float(np.median(z_band)))
	if not centers:
		return np.zeros_like(z, dtype=float)
	if len(centers) == 1:
		return np.full_like(z, medians[0], dtype=float)
	centers_arr = np.asarray(centers, dtype=float)
	medians_arr = np.asarray(medians, dtype=float)
	order = np.argsort(centers_arr)
	centers_arr = centers_arr[order]
	medians_arr = medians_arr[order]
	return np.interp(x, centers_arr, medians_arr, left=medians_arr[0], right=medians_arr[-1])


def preprocess_points(
	points: np.ndarray,
	rotation_deg: float,
	x_min: float,
	x_max: float,
	rot_compensate_enable: bool = False,
	rot_angles_ok: bool = False,
	rot_angles_deg: Optional[np.ndarray] = None,
	rot_comp_matrix: Optional[np.ndarray] = None,
	y_min: float = float("-inf"),
	y_max: float = float("inf"),
	return_keep_indices: bool = False,
	fixed_rot_matrix: Optional[np.ndarray] = None,
):
	"""先 x/y 过滤，再固定旋转，并在 rotated 基础上生成姿态补偿分支。

	y_min/y_max 默认 ±inf 即不裁剪（保持与原行为完全一致）。给定有限值时与 x 一同
	构成矩形拟合域 —— 拟合域尺寸扫描需要方域（如 12×12 m），而 y 此前无裁剪手段。

	返回 (points_rotated, points_compensated, points_xfiltered, reason, skips):
	- points_rotated    为原始 x/y 过滤后再固定 Y 轴旋转的点云，用于 /livox/lidar_rotated
	- points_compensated 为在 points_rotated 基础上再做姿态反补偿的点云；若补偿不可用则为 None
	- points_xfiltered  为原始坐标下 x/y 过滤后、旋转前的点云，用于 /livox/lidar_xfiltered
	- reason 用于上层统计/日志："ok"/"x_empty"
	- skips 为 (skip_x_empty, 0, 0)

	fixed_rot_matrix 为 ROS tf 静态变换给出的固定倾角旋转矩阵；缺省时按
	rotation_deg 用 tf.transformations 现场生成，保持旧行为。
	"""
	# 先过滤 Livox 无效零点 (0,0,0)：无反射光束填充为严格零，skip_nans 不过滤它们
	source_indices = np.arange(points.shape[0], dtype=np.int64)
	valid_mask = (points[:, 0] != 0.0) | (points[:, 1] != 0.0) | (points[:, 2] != 0.0)
	points = points[valid_mask]
	source_indices = source_indices[valid_mask]
	mask = (points[:, 0] >= x_min) & (points[:, 0] <= x_max)
	if np.isfinite(y_min) or np.isfinite(y_max):
		mask &= (points[:, 1] >= y_min) & (points[:, 1] <= y_max)
	filtered = points[mask]
	kept_indices = source_indices[mask]
	if filtered.size == 0:
		result = (None, None, None, "x_empty", (1, 0, 0))
		return result + (kept_indices,) if return_keep_indices else result
	rotated = (_apply_fixed_rotation_matrix(filtered, fixed_rot_matrix)
	           if fixed_rot_matrix is not None else _rotate_y(filtered, rotation_deg))
	compensated = None
	if rot_compensate_enable and rot_angles_ok and rot_angles_deg is not None:
		if rot_comp_matrix is not None:
			compensated = _apply_rotation_compensation_matrix(rotated, rot_comp_matrix)
		else:
			compensated = _apply_rotation_compensation(rotated, rot_angles_deg)
	result = (rotated, compensated, filtered, "ok", (0, 0, 0))
	return result + (kept_indices,) if return_keep_indices else result


def _filter_return(points: Optional[np.ndarray], keep_indices: np.ndarray,
				   return_keep_indices: bool):
	if not return_keep_indices:
		return points
	return points, np.asarray(keep_indices, dtype=np.int64)


def propagate_noise_labels(labels: Optional[np.ndarray], keep_indices: np.ndarray):
	"""按当前过滤器的输入行索引同步裁剪帧内噪点真值标签。"""
	if labels is None:
		return None
	labels = np.asarray(labels)
	indices = np.asarray(keep_indices, dtype=np.int64).reshape(-1)
	if labels.ndim != 1:
		raise ValueError("noise labels must be one-dimensional")
	if indices.size and (int(indices.min()) < 0 or int(indices.max()) >= labels.size):
		raise IndexError("keep index is outside the label array")
	return labels[indices].copy()


def _prefilter_return(points: Optional[np.ndarray], reason: str,
				  skips: Tuple[int, int, int], keep_indices: np.ndarray,
				  return_keep_indices: bool):
	if not return_keep_indices:
		return points, reason, skips
	return points, reason, skips, np.asarray(keep_indices, dtype=np.int64)


def apply_prefilter_mad(
	points_in: np.ndarray,
	prefilter_enable: bool,
	_prefilter_low: float,
	prefilter_high: float,
	prefilter_mad_enable: bool,
	prefilter_mad_k: float,
	prefilter_fallback_enable: bool,
	dirty_cfg: Optional[PrefilterDirtyConfig] = None,
	dirty_state: Optional[PrefilterDecisionState] = None,
	tide_m: float = float("nan"),
	tide_anchor_margin_m: float = 4.0,
	mad_abs_clip_m: float = 0.0,
	return_keep_indices: bool = False,
):
	"""对进入 B 队列前的点云执行预过滤与 MAD。

	说明：预过滤仅裁剪高 z 尾部，不再裁剪低 z 分位（方法一的绝对下界由 tide_anchor_margin_m 控制）。

	tide_m              : 当前潮位估计（m）；有限时启用绝对上下界剔除（对称）。
	tide_anchor_margin_m: 潮位上下各允许的最大余量（m）；
	                      z > tide_m + margin 视为空中噪点，z < tide_m - margin 视为水下误返波，均剔除。
	mad_abs_clip_m      : MAD 前的绝对残差硬截断（m）；> 0 时先剔除 |residual| > 此值的点，
	                      再在截断后的点集上重新估计 MAD 阈值，防止大浪时阈值被极端噪点拉宽。
	"""
	keep_indices = np.arange(points_in.shape[0], dtype=np.int64) if points_in is not None else np.zeros((0,), dtype=np.int64)
	if not prefilter_enable:
		if dirty_state is not None:
			dirty_state.last_mode = "disabled"
		return _prefilter_return(points_in, "ok", (0, 0, 0), keep_indices, return_keep_indices)
	# 方法一：潮位锚定绝对上下界（对称）——在分位裁剪之前先剔除明显偏离潮位的空中/水下噪点
	# z > tide_m + tide_anchor_margin_m 的点（海鸥/浪花/雨滴）或
	# z < tide_m - tide_anchor_margin_m 的点（水下结构/海底误返波）直接剔除，不受帧内分布影响
	if np.isfinite(tide_m) and tide_anchor_margin_m > 0.0:
		tide_ceil = tide_m + tide_anchor_margin_m
		tide_floor = tide_m - tide_anchor_margin_m
		z_arr = np.asarray(points_in[:, 2], dtype=float)
		mask_tide = (z_arr >= tide_floor) & (z_arr <= tide_ceil)
		if mask_tide.any():
			points_in = points_in[mask_tide]
			keep_indices = keep_indices[mask_tide]
	dirty_cfg = dirty_cfg if dirty_cfg is not None else PrefilterDirtyConfig(enable=False)
	if dirty_state is not None:
		dirty_state.resize(dirty_cfg.history_size)
	do_prefilter = True
	do_mad = bool(prefilter_mad_enable)
	if dirty_cfg.enable:
		dirty_score, tail_ratio, connected_ratio, persistence, tail_cells = _compute_dirty_metrics(
			points_in,
			dirty_cfg,
			dirty_state,
		)
		if dirty_state is not None:
			dirty_state.last_dirty_score = dirty_score
			dirty_state.last_tail_ratio = tail_ratio
			dirty_state.last_connected_ratio = connected_ratio
			dirty_state.last_persistence = persistence
			dirty_state.tail_history.append(tail_cells)
		if dirty_score < float(dirty_cfg.filter_score_threshold):
			do_prefilter = False
			do_mad = False
			if dirty_state is not None:
				dirty_state.last_mode = "bypass"
		elif dirty_score < float(dirty_cfg.mad_score_threshold):
			do_mad = False
			if dirty_state is not None:
				dirty_state.last_mode = "tail_only"
		else:
			if dirty_state is not None:
				dirty_state.last_mode = "tail_mad" if do_mad else "tail_only"
	else:
		if dirty_state is not None:
			dirty_state.last_mode = "tail_mad" if do_mad else "tail_only"
	if not do_prefilter:
		return _prefilter_return(points_in, "ok", (0, 0, 0), keep_indices, return_keep_indices)
	filtered, tail_indices = _prefilter_high_tail_by_x_bands(
		points_in,
		prefilter_high,
		prefilter_fallback_enable,
		return_keep_indices=True,
	)
	if filtered is None or filtered.size == 0:
		if prefilter_fallback_enable:
			filtered, tail_indices = _prefilter_high_tail_by_x_bands(
				points_in, 99.5, True, return_keep_indices=True)
			if filtered is None or filtered.size == 0:
				return _prefilter_return(None, "prefilter_empty", (0, 1, 0), np.zeros((0,), dtype=np.int64), return_keep_indices)
		else:
			return _prefilter_return(None, "prefilter_empty", (0, 1, 0), np.zeros((0,), dtype=np.int64), return_keep_indices)
	points_out = filtered
	keep_indices = keep_indices[tail_indices]
	if do_mad and points_out.size > 0:
		baseline = _local_median_surface(points_out)
		zv = np.asarray(points_out[:, 2], dtype=float)
		residual = zv - baseline
		med = np.median(residual)
		# 方法二：绝对米数残差硬截断——防止大浪时 MAD 阈值被极端噪点拉宽
		# 先剔除 |residual - med| > mad_abs_clip_m 的点，再在截断后的点集上重新估计 MAD
		if mad_abs_clip_m > 0.0:
			mask_abs = np.abs(residual - med) <= mad_abs_clip_m
			if mask_abs.any():
				points_out = points_out[mask_abs]
				keep_indices = keep_indices[mask_abs]
				baseline = _local_median_surface(points_out)
				zv = np.asarray(points_out[:, 2], dtype=float)
				residual = zv - baseline
				med = np.median(residual)
		mad = np.median(np.abs(residual - med)) + 1e-9
		th = prefilter_mad_k * 1.4826 * mad
		mask_mad = np.abs(residual - med) <= th
		if not mask_mad.any():
			if prefilter_fallback_enable:
				return _prefilter_return(points_out, "ok", (0, 0, 0), keep_indices, return_keep_indices)
			return _prefilter_return(None, "mad_empty", (0, 0, 1), np.zeros((0,), dtype=np.int64), return_keep_indices)
		points_out = points_out[mask_mad]
		keep_indices = keep_indices[mask_mad]
	return _prefilter_return(points_out, "ok", (0, 0, 0), keep_indices, return_keep_indices)


def apply_sor(
	points: np.ndarray,
	k_neighbors: int,
	std_ratio: float,
	return_keep_indices: bool = False,
):
	"""方法五：统计离群点剔除 (Statistical Outlier Removal, SOR)。

	对每个点计算到其 k 个最近邻的平均距离，若该均值距离 > 全局均值 + std_ratio * 全局标准差，
	则视为孤立噪点并剔除。

	与 ROR 的区别：
	  - ROR 使用固定半径，对远近密度差异大的场景（LiDAR 远近点间距不同）敏感
	  - SOR 基于统计距离，自适应不同距离处的点云密度，更适合 LiDAR 扫描特性

	真实波浪点成簇分布，k-NN 距离小且稳定；孤立噪点 k-NN 距离显著偏大。
	计算复杂度 O(N k log N)，使用 cKDTree。
	"""
	all_indices = np.arange(points.shape[0], dtype=np.int64) if points is not None else np.zeros((0,), dtype=np.int64)
	if points is None or points.size == 0:
		return _filter_return(points, all_indices, return_keep_indices)
	if not _HAS_SCIPY:
		rospy.logwarn_once("[prefilter][SOR] scipy 不可用，跳过统计离群点剔除")
		return _filter_return(points, all_indices, return_keep_indices)
	k = max(1, int(k_neighbors))
	if float(std_ratio) <= 0.0:
		return _filter_return(points, all_indices, return_keep_indices)
	if points.shape[0] <= k:
		return _filter_return(points, all_indices, return_keep_indices)
	tree = _KDTree(points[:, :3])
	# query 返回 (distances, indices)，含自身（距离=0），取 [1:k+1] 跳过自身
	dists, _ = tree.query(points[:, :3], k=k + 1)
	mean_dists = np.mean(dists[:, 1:], axis=1)          # 每点到k近邻的均值距离
	global_mean = float(np.mean(mean_dists))
	global_std  = float(np.std(mean_dists))
	threshold = global_mean + float(std_ratio) * global_std
	mask = mean_dists <= threshold
	if not mask.any():
		return _filter_return(points, all_indices, return_keep_indices)  # 全部剔除时退化保留
	return _filter_return(points[mask], np.flatnonzero(mask), return_keep_indices)


def apply_min_cluster_filter(
	points: np.ndarray,
	cluster_radius: float,
	min_cluster_size: int,
	return_keep_indices: bool = False,
):
	"""方法六：最小聚类尺寸过滤 (Minimum Cluster Size Filter)。

	在 cluster_radius(m) 范围内做连通性分析，把所有点按空间邻近关系划分为若干连通簇，
	丢弃点数 < min_cluster_size 的小簇（孤立噪点/雨滴/海鸥等单点或极小簇）。

	真实波浪点成片、成簇，构成大尺度连通面；噪点通常是孤立单点或极小簇。
	算法采用 BFS + cKDTree 批量扩展，复杂度约 O(N log N)。
	"""
	all_indices = np.arange(points.shape[0], dtype=np.int64) if points is not None else np.zeros((0,), dtype=np.int64)
	if points is None or points.size == 0:
		return _filter_return(points, all_indices, return_keep_indices)
	if not _HAS_SCIPY:
		rospy.logwarn_once("[prefilter][MCF] scipy 不可用，跳过最小聚类尺寸过滤")
		return _filter_return(points, all_indices, return_keep_indices)
	r = float(cluster_radius)
	min_sz = max(1, int(min_cluster_size))
	if r <= 0.0 or points.shape[0] < min_sz:
		return _filter_return(points, all_indices, return_keep_indices)
	tree = _KDTree(points[:, :3])
	n = points.shape[0]
	labels = -np.ones(n, dtype=np.int32)  # -1 = 未访问
	cluster_id = 0
	for i in range(n):
		if labels[i] != -1:
			continue
		# BFS 扩展
		queue = [i]
		labels[i] = cluster_id
		head = 0
		while head < len(queue):
			cur = queue[head]
			head += 1
			neighbors = tree.query_ball_point(points[cur, :3], r=r)
			for nb in neighbors:
				if labels[nb] == -1:
					labels[nb] = cluster_id
					queue.append(nb)
		cluster_id += 1
	# 统计每簇大小，保留大簇
	sizes = np.bincount(labels, minlength=cluster_id)
	keep_clusters = np.flatnonzero(sizes >= min_sz)
	keep_set = set(keep_clusters.tolist())
	mask = np.array([labels[i] in keep_set for i in range(n)], dtype=bool)
	if not mask.any():
		return _filter_return(points, all_indices, return_keep_indices)  # 退化保留
	return _filter_return(points[mask], np.flatnonzero(mask), return_keep_indices)


def apply_ror(
	points: np.ndarray,
	radius: float,
	min_neighbors: int,
	return_keep_indices: bool = False,
):
	"""方法三：半径离群点剔除 (Radius Outlier Removal)。

	对每个点在 radius(m) 内统计邻居数（含自身），邻居数 < min_neighbors 的点视为孤立噪点剔除。
	空中噪点（海鸥、浪沫）孤立、稀疏；水面点密集，邻居多，因此对空中噪点高效。
	计算复杂度 O(N log N)，使用 cKDTree。
	不可用 scipy 时直接返回原始点云（降级处理）。
	"""
	all_indices = np.arange(points.shape[0], dtype=np.int64) if points is not None else np.zeros((0,), dtype=np.int64)
	if points is None or points.size == 0:
		return _filter_return(points, all_indices, return_keep_indices)
	if not _HAS_SCIPY:
		rospy.logwarn_once("[prefilter][ROR] scipy 不可用，跳过半径离群点剔除")
		return _filter_return(points, all_indices, return_keep_indices)
	if int(min_neighbors) <= 0 or float(radius) <= 0.0:
		return _filter_return(points, all_indices, return_keep_indices)
	# 点数不足 min_neighbors 时不可能有任何点满足邻居条件，直接返回原点云
	if points.shape[0] < int(min_neighbors):
		return _filter_return(points, all_indices, return_keep_indices)
	tree = _KDTree(points[:, :3])
	# query_ball_point 返回每个点 radius 内所有邻居（含自身），count_only=True 更快
	counts = tree.query_ball_point(points[:, :3], r=float(radius), return_length=True)
	mask = np.asarray(counts, dtype=int) >= int(min_neighbors)
	if not mask.any():
		return _filter_return(points, all_indices, return_keep_indices)  # 全部剔除时退化保留，避免帧丢失
	return _filter_return(points[mask], np.flatnonzero(mask), return_keep_indices)


class TemporalConsistencyFilter:
	"""方法四：帧间时序一致性过滤。

	维护最近 window_frames 帧的体素占用计数，当前帧中落在
	"累计出现次数 >= min_frame_count 的体素"内的点才保留。

	体素化粒度 voxel_size_m 应略大于点云点间距（典型 0.3~0.5m）。
	延迟 = window_frames 帧（约 window_frames × 帧周期）。

	线程安全：单线程调用（与点云回调线程相同），无需加锁。
	"""

	def __init__(
		self,
		window_frames: int = 3,
		min_frame_count: int = 2,
		voxel_size_m: float = 0.4,
	) -> None:
		self.window_frames = max(1, int(window_frames))
		self.min_frame_count = max(1, int(min_frame_count))
		self.voxel_size_m = max(0.01, float(voxel_size_m))
		# 滑动窗口：每帧存一个 set(voxel_key)
		self._frame_sets: Deque[Set[Tuple[int, int, int]]] = deque(maxlen=self.window_frames)
		# 累计计数：voxel_key -> 最近 window_frames 帧中出现次数
		self._counts: Dict[Tuple[int, int, int], int] = {}

	def _voxelize(self, points: np.ndarray) -> Set[Tuple[int, int, int]]:
		"""将点云转为体素 key 集合。"""
		vs = self.voxel_size_m
		ix = np.floor(points[:, 0] / vs).astype(np.int32)
		iy = np.floor(points[:, 1] / vs).astype(np.int32)
		iz = np.floor(points[:, 2] / vs).astype(np.int32)
		return set(zip(ix.tolist(), iy.tolist(), iz.tolist()))

	def update_and_filter(self, points: np.ndarray, return_keep_indices: bool = False):
		"""用当前帧更新占用计数，返回保留时序一致点的点云。

		冷启动阶段（帧数 < window_frames）：尚未累积足够帧，直接返回原始点云，
		避免冷启动阶段因计数不足而大量误删真实海浪点。
		"""
		all_indices = np.arange(points.shape[0], dtype=np.int64) if points is not None else np.zeros((0,), dtype=np.int64)
		if points is None or points.size == 0:
			return _filter_return(points, all_indices, return_keep_indices)
		cur_set = self._voxelize(points)
		# 滑出窗口的帧：将其体素计数 -1
		if len(self._frame_sets) == self.window_frames:
			old_set = self._frame_sets[0]  # deque 满时左端即将滑出
			for key in old_set:
				if key in self._counts:
					self._counts[key] -= 1
					if self._counts[key] <= 0:
						del self._counts[key]
		# 滑入当前帧
		self._frame_sets.append(cur_set)
		for key in cur_set:
			self._counts[key] = self._counts.get(key, 0) + 1
		# 冷启动：帧数不足，直接返回
		if len(self._frame_sets) < self.min_frame_count:
			return _filter_return(points, all_indices, return_keep_indices)
		# 过滤：只保留出现次数 >= min_frame_count 的体素内的点
		vs = self.voxel_size_m
		ix = np.floor(points[:, 0] / vs).astype(np.int32)
		iy = np.floor(points[:, 1] / vs).astype(np.int32)
		iz = np.floor(points[:, 2] / vs).astype(np.int32)
		keep = np.array([
			self._counts.get((int(ix[i]), int(iy[i]), int(iz[i])), 0) >= self.min_frame_count
			for i in range(len(points))
		], dtype=bool)
		if not keep.any():
			return _filter_return(points, all_indices, return_keep_indices)  # 全部剔除时退化保留
		return _filter_return(points[keep], np.flatnonzero(keep), return_keep_indices)

	def reset(self) -> None:
		self._frame_sets.clear()
		self._counts.clear()


class FixedLinearDetrender:
	"""固定线性去趋势：先估计一次平面，再对后续帧统一去趋势。"""

	def __init__(self, init_frames: int = 30, min_points: int = 30000) -> None:
		self.init_frames = max(1, int(init_frames))
		self.min_points = max(3, int(min_points))
		self.frames_used = 0
		self.points_used = 0
		self._sum_x = 0.0
		self._sum_y = 0.0
		self._sum_z = 0.0
		self._sum_xx = 0.0
		self._sum_xy = 0.0
		self._sum_yy = 0.0
		self._sum_xz = 0.0
		self._sum_yz = 0.0
		self._coef = np.array([0.0, 0.0, 0.0], dtype=np.float64)
		self.ready = False

	def _accumulate(self, points: np.ndarray) -> None:
		if points is None or points.size == 0:
			return
		if points.shape[1] < 3:
			return
		x = points[:, 0]
		y = points[:, 1]
		z = points[:, 2]
		mask = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
		if not np.any(mask):
			return
		x = x[mask].astype(np.float64, copy=False)
		y = y[mask].astype(np.float64, copy=False)
		z = z[mask].astype(np.float64, copy=False)
		n = int(x.size)
		if n < 3:
			return
		self.frames_used += 1
		self.points_used += n
		self._sum_x += float(np.sum(x))
		self._sum_y += float(np.sum(y))
		self._sum_z += float(np.sum(z))
		self._sum_xx += float(np.sum(x * x))
		self._sum_xy += float(np.sum(x * y))
		self._sum_yy += float(np.sum(y * y))
		self._sum_xz += float(np.sum(x * z))
		self._sum_yz += float(np.sum(y * z))

	def _fit(self) -> bool:
		if self.points_used < self.min_points:
			return False
		m = np.array(
			[
				[self._sum_xx, self._sum_xy, self._sum_x],
				[self._sum_xy, self._sum_yy, self._sum_y],
				[self._sum_x, self._sum_y, float(self.points_used)],
			],
			dtype=np.float64,
		)
		rhs = np.array([self._sum_xz, self._sum_yz, self._sum_z], dtype=np.float64)
		try:
			coef, _, _, _ = np.linalg.lstsq(m, rhs, rcond=None)
		except Exception:
			return False
		if coef.size != 3 or not np.all(np.isfinite(coef)):
			return False
		self._coef = coef
		self.ready = True
		return True

	def coefficients(self) -> Tuple[float, float, float]:
		return float(self._coef[0]), float(self._coef[1]), float(self._coef[2])

	def apply(self, points: np.ndarray) -> np.ndarray:
		if (not self.ready) or points is None or points.size == 0:
			return points
		out = points.copy()
		x = out[:, 0].astype(np.float64, copy=False)
		y = out[:, 1].astype(np.float64, copy=False)
		trend = self._coef[0] * x + self._coef[1] * y + self._coef[2]
		out[:, 2] = (out[:, 2].astype(np.float64, copy=False) - trend).astype(out.dtype, copy=False)
		return out

	def update_and_apply(self, points: np.ndarray) -> Tuple[np.ndarray, bool]:
		"""返回 (去趋势后点云, 本帧是否刚完成平面估计)。"""
		just_ready = False
		if not self.ready:
			self._accumulate(points)
			if self.frames_used >= self.init_frames:
				just_ready = self._fit()
		if self.ready:
			return self.apply(points), just_ready
		return points, False


class BestFrameSelector:
	"""按秒选择点数最多的帧，并支持超时兜底发布。"""

	def __init__(self) -> None:
		self.current_sec: Optional[int] = None
		self.best_cloud: Optional[np.ndarray] = None
		self.best_count: int = -1
		self.best_stamp: Optional[rospy.Time] = None

	def update(self, points: np.ndarray, stamp: rospy.Time) -> Optional[Tuple[np.ndarray, rospy.Time, int]]:
		sec = int(stamp.to_sec())
		if self.current_sec is None:
			self.current_sec = sec
		if sec != self.current_sec:
			prev = None
			if self.best_cloud is not None and self.best_stamp is not None:
				prev = (self.best_cloud, self.best_stamp, self.best_count)
			self.current_sec = sec
			self.best_cloud = points
			self.best_count = points.shape[0]
			self.best_stamp = stamp
			return prev
		count = points.shape[0]
		if count > self.best_count:
			self.best_count = count
			self.best_cloud = points
			self.best_stamp = stamp
		return None

	def flush_timeout(
		self, now: rospy.Time, timeout: float = 0.9
	) -> Optional[Tuple[np.ndarray, rospy.Time, int]]:
		if self.best_cloud is None or self.best_stamp is None:
			return None
		elapsed = now.to_sec() - self.best_stamp.to_sec()
		if elapsed < timeout:
			return None
		prev = (self.best_cloud, self.best_stamp, self.best_count)
		self.current_sec = None
		self.best_cloud = None
		self.best_count = -1
		self.best_stamp = None
		return prev
