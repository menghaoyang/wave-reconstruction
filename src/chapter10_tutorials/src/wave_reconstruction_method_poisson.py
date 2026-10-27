import numpy as np

try:
	import open3d as o3d  # type: ignore
except Exception:
	o3d = None


def _tensor_to_numpy_1d(value) -> np.ndarray:
	if hasattr(value, "numpy"):
		arr = value.numpy()
	else:
		arr = np.asarray(value)
	arr = np.asarray(arr).reshape(-1)
	if arr.dtype == object:
		arr = np.array([float(v) for v in arr], dtype=np.float32)
	else:
		arr = arr.astype(np.float32, copy=False)
	return arr


def reconstruct_surface(
	x: np.ndarray,
	y: np.ndarray,
	z: np.ndarray,
	x_centers: np.ndarray,
	y_centers: np.ndarray,
	depth: int,
	scale: float,
	density_quantile: float,
	normal_radius: float,
	normal_nn: int,
	ray_margin: float,
) -> np.ndarray:
	if o3d is None:
		raise RuntimeError("open3d is not installed")
	if x.size == 0:
		return np.zeros((x_centers.size, y_centers.size), dtype=np.float32)
	grid_x, grid_y = np.meshgrid(x_centers, y_centers, indexing="ij")
	pts = np.stack([x, y, z], axis=1)
	pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
	pcd.estimate_normals(
		search_param=o3d.geometry.KDTreeSearchParamHybrid(
			radius=max(float(normal_radius), 1e-3),
			max_nn=max(4, int(normal_nn)),
		)
	)
	pcd.orient_normals_to_align_with_direction(np.array([0.0, 0.0, 1.0], dtype=np.float64))
	mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
		pcd,
		depth=max(4, int(depth)),
		scale=max(1.0, float(scale)),
		linear_fit=True,
	)
	dens = np.asarray(densities)
	if dens.size > 0:
		q = float(np.clip(density_quantile, 0.0, 0.5))
		th = np.quantile(dens, q)
		mesh.remove_vertices_by_mask(dens < th)
	mesh.remove_duplicated_vertices()
	mesh.remove_degenerate_triangles()
	mesh.remove_unreferenced_vertices()
	xmin, xmax = float(np.min(x_centers)), float(np.max(x_centers))
	ymin, ymax = float(np.min(y_centers)), float(np.max(y_centers))
	bbox = o3d.geometry.AxisAlignedBoundingBox(
		min_bound=(xmin, ymin, float(np.nanmin(z) - ray_margin)),
		max_bound=(xmax, ymax, float(np.nanmax(z) + ray_margin)),
	)
	mesh = mesh.crop(bbox)
	if len(mesh.triangles) == 0:
		raise RuntimeError("Poisson mesh is empty after crop")
	if not hasattr(o3d, "t"):
		raise RuntimeError("open3d.t is unavailable")
	tmesh = o3d.t.geometry.TriangleMesh.from_legacy(mesh)
	scene = o3d.t.geometry.RaycastingScene()
	_ = scene.add_triangles(tmesh)
	z_top = float(np.nanmax(z) + ray_margin)
	origins = np.stack([grid_x.ravel(), grid_y.ravel(), np.full(grid_x.size, z_top)], axis=1).astype(np.float32)
	directions = np.tile(np.array([0.0, 0.0, -1.0], dtype=np.float32), (origins.shape[0], 1))
	rays = np.concatenate([origins, directions], axis=1)
	h = np.full(origins.shape[0], np.nan, dtype=np.float32)
	step = max(1024, x_centers.size)
	for s in range(0, rays.shape[0], step):
		batch = rays[s:s + step]
		res = scene.cast_rays(o3d.core.Tensor(batch))
		t_hit = _tensor_to_numpy_1d(res["t_hit"])
		mask = np.isfinite(t_hit)
		if np.any(mask):
			idx = np.nonzero(mask)[0]
			h[s + idx] = origins[s + idx, 2] + directions[s + idx, 2] * t_hit[idx]
	surface = h.reshape(grid_x.shape)
	if np.isnan(surface).all():
		raise RuntimeError("No Poisson intersections found")
	fallback = float(np.nanmean(surface)) if np.isfinite(np.nanmean(surface)) else float(np.nanmean(z))
	return np.where(np.isnan(surface), fallback, surface).astype(np.float32)
