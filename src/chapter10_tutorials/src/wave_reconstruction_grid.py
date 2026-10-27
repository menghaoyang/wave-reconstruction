"""网格工具模块。

提供网格化、边界计算与 NaN 填充等基础操作。
"""

from typing import Optional, Tuple

import numpy as np

try:
	import rospy  # type: ignore
except ImportError:  # pragma: no cover
	rospy = None


def _log_debug_throttle(period_sec: float, msg: str) -> None:
	if rospy is None:
		return
	try:
		rospy.logdebug_throttle(period_sec, msg)
	except Exception:
		rospy.logdebug(msg)


def fill_nan_local(grid: np.ndarray, iterations: int = 2, kernel_size: int = 3) -> np.ndarray:
	"""用邻域平均迭代填充 NaN，降低边界/空洞误差。

	iterations: 迭代次数（越大越平滑）
	kernel_size: 邻域窗口大小（建议奇数）
	"""
	g = grid.copy()
	ks = max(3, int(kernel_size))
	pad = ks // 2
	for _ in range(max(1, iterations)):
		finite = np.isfinite(g)
		if finite.sum() == g.size:
			break
		sum_nb = np.zeros_like(g, dtype=float)
		cnt_nb = np.zeros_like(g, dtype=float)
		for di in range(-pad, pad + 1):
			for dj in range(-pad, pad + 1):
				if di == 0 and dj == 0:
					continue
				shifted = np.full_like(g, np.nan)
				# 计算有效覆盖区域
				i_src_start = max(0, -di)
				i_src_end = g.shape[0] - max(0, di)
				j_src_start = max(0, -dj)
				j_src_end = g.shape[1] - max(0, dj)
				i_dst_start = max(0, di)
				i_dst_end = g.shape[0] - max(0, -di)
				j_dst_start = max(0, dj)
				j_dst_end = g.shape[1] - max(0, -dj)
				# 将源区域平移到目标位置，越界部分保持 NaN
				shifted[i_dst_start:i_dst_end, j_dst_start:j_dst_end] = g[i_src_start:i_src_end, j_src_start:j_src_end]
				mask = np.isfinite(shifted)
				sum_nb[mask] += shifted[mask]
				cnt_nb[mask] += 1.0
		fill = (cnt_nb > 0) & (~np.isfinite(g))
		g[fill] = sum_nb[fill] / np.maximum(cnt_nb[fill], 1.0)
	return g


def edges_from_centers(centers: np.ndarray) -> np.ndarray:
	"""由中心点推算边界，首尾外扩半个间距。

	用于将规则网格中心转换为 bin 边界，便于查找点落在哪个网格单元。
	"""
	if centers.size < 2:
		return np.array([])
	spacing = np.diff(centers)
	first = centers[0] - spacing[0] * 0.5
	last = centers[-1] + spacing[-1] * 0.5
	mids = centers[:-1] + spacing * 0.5
	return np.concatenate(([first], mids, [last]))


def grid_average_height(
	x: np.ndarray,
	y: np.ndarray,
	z: np.ndarray,
	resolution: int,
	bounds: Optional[Tuple[float, float, float, float]] = None,
	min_bbox_area: float = 1.0,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]:
	"""将散点投影到规则网格，求平均高度，返回网格、中心坐标、计数与面积。"""
	res = max(8, int(resolution))
	if bounds is None:
		x_min, x_max = np.percentile(x, [1, 99])
		y_min, y_max = np.percentile(y, [1, 99])
	else:
		x_min, x_max, y_min, y_max = bounds
	if (x_max - x_min) < 1e-9:
		x_max = x_min + 1e-3
	if (y_max - y_min) < 1e-9:
		y_max = y_min + 1e-3
	# 保证拟合区域面积不低于最小阈值，避免极小包围盒导致不稳定
	w_x = x_max - x_min
	w_y = y_max - y_min
	area_box = w_x * w_y
	if area_box < min_bbox_area:
		scale = np.sqrt(min_bbox_area / max(area_box, 1e-12))
		c_x = 0.5 * (x_min + x_max)
		c_y = 0.5 * (y_min + y_max)
		half_x = max(5e-4, 0.5 * w_x * scale)
		half_y = max(5e-4, 0.5 * w_y * scale)
		x_min = c_x - half_x
		x_max = c_x + half_x
		y_min = c_y - half_y
		y_max = c_y + half_y
	x_edges = np.linspace(x_min, x_max, res + 1)
	y_edges = np.linspace(y_min, y_max, res + 1)
	x_centers = 0.5 * (x_edges[:-1] + x_edges[1:])
	y_centers = 0.5 * (y_edges[:-1] + y_edges[1:])

	sums, _, _ = np.histogram2d(x, y, bins=[x_edges, y_edges], weights=z)
	counts, _, _ = np.histogram2d(x, y, bins=[x_edges, y_edges])
	with np.errstate(invalid="ignore"):
		grid = sums / counts
	grid[counts == 0] = np.nan
	area = float((x_edges[-1] - x_edges[0]) * (y_edges[-1] - y_edges[0]))
	return grid, x_centers, y_centers, counts, area


def grid_with_dynamic_bounds(
	x: np.ndarray,
	y: np.ndarray,
	z: np.ndarray,
	resolution: int,
	adaptive_bbox: bool,
	adaptive_bbox_low_quantiles,
	adaptive_bbox_min_coverage: float,
	min_bbox_area: float,
	adaptive_bbox_debug: bool = False,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]:
	"""在多组分位裁剪中挑选填充率最高的边界，避免稀疏尾部拉大网格范围。

	逻辑：遍历候选分位边界 → 计算覆盖率与填充率 → 选择满足覆盖率阈值且得分最高者。
	"""
	res = max(8, int(resolution))
	if not adaptive_bbox or not adaptive_bbox_low_quantiles:
		return grid_average_height(x, y, z, res, bounds=None, min_bbox_area=min_bbox_area)

	total_points = int(x.shape[0])
	best = None  # 满足 coverage 的最佳
	best_any = None  # 不满足 coverage 时的备用
	for q_low in adaptive_bbox_low_quantiles:
		if not (0.0 < q_low < 50.0):
			continue
		q_high = 100.0 - q_low
		x_min, x_max = np.percentile(x, [q_low, q_high])
		y_min, y_max = np.percentile(y, [q_low, q_high])
		if (x_max - x_min) < 1e-9 or (y_max - y_min) < 1e-9:
			continue
		grid, x_centers, y_centers, counts, area = grid_average_height(
			x,
			y,
			z,
			res,
			bounds=(float(x_min), float(x_max), float(y_min), float(y_max)),
			min_bbox_area=min_bbox_area,
		)
		used_points = int(np.sum(counts))
		coverage = float(used_points) / float(total_points) if total_points > 0 else 0.0
		filled = counts > 0
		filled_cells = int(np.count_nonzero(filled))
		total_cells = counts.size
		fill_ratio = float(filled_cells) / float(total_cells) if total_cells > 0 else 0.0
		mean_count = float(np.mean(counts[filled])) if filled_cells > 0 else 0.0
		score = (fill_ratio, mean_count, -area)
		if adaptive_bbox_debug:
			_log_debug_throttle(
				5.0,
				"[grid] bbox q_low=%.2f coverage=%.3f fill=%.3f mean=%.3f area=%.1f"
				% (float(q_low), coverage, fill_ratio, mean_count, area),
			)
		if coverage >= adaptive_bbox_min_coverage:
			if best is None or score > best[0]:
				best = (score, grid, x_centers, y_centers, counts, area)
		if best_any is None or score > best_any[0]:
			best_any = (score, grid, x_centers, y_centers, counts, area)

	if best is None:
		if best_any is None:
			return grid_average_height(x, y, z, res, bounds=None, min_bbox_area=min_bbox_area)
		_, grid, x_centers, y_centers, counts, area = best_any
	else:
		_, grid, x_centers, y_centers, counts, area = best
	return grid, x_centers, y_centers, counts, area
