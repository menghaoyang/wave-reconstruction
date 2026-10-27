import numpy as np


def _basis(dx: np.ndarray, dy: np.ndarray, poly_order: int) -> np.ndarray:
	if poly_order <= 0:
		return np.stack([np.ones_like(dx)], axis=1)
	if poly_order == 1:
		return np.stack([np.ones_like(dx), dx, dy], axis=1)
	return np.stack(
		[
			np.ones_like(dx),
			dx,
			dy,
			dx * dx,
			dx * dy,
			dy * dy,
		],
		axis=1,
	)


def _term_count(poly_order: int) -> int:
	if poly_order <= 0:
		return 1
	if poly_order == 1:
		return 3
	return 6


def _build_spatial_hash(x: np.ndarray, y: np.ndarray, cell_size: float):
	x_min = float(np.min(x))
	y_min = float(np.min(y))
	ix = np.floor((x - x_min) / cell_size).astype(np.int32)
	iy = np.floor((y - y_min) / cell_size).astype(np.int32)
	hash_map = {}
	for idx, (cx, cy) in enumerate(zip(ix, iy)):
		key = (int(cx), int(cy))
		hash_map.setdefault(key, []).append(idx)
	return hash_map, x_min, y_min


def _gather_neighbor_indices(
	hash_map,
	x0: float,
	y0: float,
	x_min: float,
	y_min: float,
	cell_size: float,
	search_cells: int,
) -> np.ndarray:
	cx = int(np.floor((x0 - x_min) / cell_size))
	cy = int(np.floor((y0 - y_min) / cell_size))
	indices = []
	for dx_cell in range(-search_cells, search_cells + 1):
		for dy_cell in range(-search_cells, search_cells + 1):
			pts = hash_map.get((cx + dx_cell, cy + dy_cell))
			if pts:
				indices.extend(pts)
	if not indices:
		return np.empty(0, dtype=np.int32)
	return np.asarray(indices, dtype=np.int32)


def reconstruct_surface(
	x: np.ndarray,
	y: np.ndarray,
	z: np.ndarray,
	x_centers: np.ndarray,
	y_centers: np.ndarray,
	radius: float,
	regularization: float,
	batch_size: int,
	poly_order: int = 2,
	mls_min_points: int = 12,
) -> np.ndarray:
	"""Classic local polynomial MLS surface reconstruction.

	For each query location, fit a weighted local polynomial in local coordinates
	(dx, dy) by solving a regularized least-squares problem, then evaluate at
	the query center (dx=dy=0).
	"""
	grid_x, grid_y = np.meshgrid(x_centers, y_centers, indexing="ij")
	grid_pts = np.stack([grid_x.ravel(), grid_y.ravel()], axis=1)
	if x.size == 0:
		out = np.full(grid_pts.shape[0], np.nan, dtype=np.float32)
		return out.reshape(grid_x.shape)

	order = int(np.clip(int(poly_order), 0, 2))
	n_terms = _term_count(order)
	min_points = max(int(mls_min_points), n_terms)

	if radius <= 0.0:
		dx = float(np.mean(np.diff(x_centers))) if x_centers.size > 1 else 1.0
		dy = float(np.mean(np.diff(y_centers))) if y_centers.size > 1 else 1.0
		radius_eff = max(abs(dx), abs(dy), 1.0)
	else:
		radius_eff = float(radius)
	radius_sq = radius_eff * radius_eff
	sigma = max(radius_eff * 0.5, 1e-3)
	sigma_sq = sigma * sigma
	cell_size = max(radius_eff, 1e-6)
	search_cells = max(1, int(np.ceil(radius_eff / cell_size)))

	hash_map, x_min, y_min = _build_spatial_hash(x, y, cell_size)
	out = np.empty(grid_pts.shape[0], dtype=np.float32)
	step = max(1, int(batch_size))
	l2 = max(0.0, float(regularization))

	for start in range(0, grid_pts.shape[0], step):
		batch = grid_pts[start : start + step]
		for local_idx, (x0, y0) in enumerate(batch):
			neighbors = _gather_neighbor_indices(
				hash_map,
				float(x0),
				float(y0),
				x_min,
				y_min,
				cell_size,
				search_cells,
			)
			if neighbors.size < n_terms:
				out[start + local_idx] = np.nan
				continue

			dx = x[neighbors] - float(x0)
			dy = y[neighbors] - float(y0)
			dist2 = dx * dx + dy * dy
			inside = dist2 <= radius_sq
			if np.count_nonzero(inside) >= min_points:
				sel = inside
			else:
				keep = min(max(min_points, n_terms), neighbors.size)
				nearest = np.argpartition(dist2, keep - 1)[:keep]
				sel = np.zeros_like(dist2, dtype=bool)
				sel[nearest] = True

			dx_sel = dx[sel]
			dy_sel = dy[sel]
			z_sel = z[neighbors][sel]
			d2_sel = dist2[sel]
			weights = np.exp(-0.5 * d2_sel / sigma_sq)
			if np.count_nonzero(weights > 1e-12) < n_terms:
				out[start + local_idx] = np.nan
				continue

			P = _basis(dx_sel, dy_sel, order)
			WP = P * weights[:, None]
			A = P.T @ WP
			A.flat[:: (A.shape[0] + 1)] += l2
			b = P.T @ (weights * z_sel)
			try:
				coef = np.linalg.solve(A, b)
			except np.linalg.LinAlgError:
				coef, *_ = np.linalg.lstsq(A, b, rcond=None)
			out[start + local_idx] = float(coef[0])

	surface = out.reshape(grid_x.shape)
	mean_val = float(np.nanmean(surface)) if np.isfinite(np.nanmean(surface)) else 0.0
	return np.where(np.isnan(surface), mean_val, surface).astype(np.float32)
