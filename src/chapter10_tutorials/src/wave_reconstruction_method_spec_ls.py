import numpy as np


def _canonical_half_plane_mask(kx_flat: np.ndarray, ky_flat: np.ndarray) -> np.ndarray:
	"""Keep one canonical representative for each (+k, -k) mirrored pair."""
	eps = 1e-12
	return (ky_flat > eps) | ((np.abs(ky_flat) <= eps) & (kx_flat > eps))


def reconstruct_surface_and_spectrum(
	x: np.ndarray,
	y: np.ndarray,
	z: np.ndarray,
	x_centers: np.ndarray,
	y_centers: np.ndarray,
	cutoff: float,
	peak_min_k_ratio: float,
	peak_max_k_ratio: float,
	regularization: float,
	max_points: int,
	k_batch_size: int,
	top_components: int,
):
	"""Estimate spectrum directly on irregular points with per-frequency LS fit.

	Each candidate (kx, ky) fits z ~ a*cos(phase) + b*sin(phase) by a 2x2
	regularized least-squares solve. To avoid mirrored (+k, -k) double-counting,
	only one canonical half-plane is fitted/synthesized. A global gain is then
	applied so reconstructed variance matches input variance.
	"""
	res_x = int(x_centers.size)
	res_y = int(y_centers.size)
	if res_x <= 0 or res_y <= 0:
		empty = np.zeros((max(res_x, 1), max(res_y, 1)), dtype=np.float32)
		return empty, empty, empty, empty, 0.0, 0.0
	if x.size == 0:
		grid_x, grid_y = np.meshgrid(x_centers, y_centers, indexing="ij")
		empty = np.zeros_like(grid_x, dtype=np.float32)
		freqs_x = np.fft.fftshift(np.fft.fftfreq(res_x, d=1.0))
		freqs_y = np.fft.fftshift(np.fft.fftfreq(res_y, d=1.0))
		kx, ky = np.meshgrid(freqs_x, freqs_y, indexing="ij")
		return empty, empty, kx.astype(np.float32), ky.astype(np.float32), 0.0, 0.0

	dx_grid = float(np.mean(np.diff(x_centers))) if res_x > 1 else 1.0
	dy_grid = float(np.mean(np.diff(y_centers))) if res_y > 1 else 1.0
	freqs_x = np.fft.fftshift(np.fft.fftfreq(res_x, d=dx_grid))
	freqs_y = np.fft.fftshift(np.fft.fftfreq(res_y, d=dy_grid))
	kx, ky = np.meshgrid(freqs_x, freqs_y, indexing="ij")
	k_mag = np.sqrt(kx * kx + ky * ky)
	k_flat_x = kx.ravel()
	k_flat_y = ky.ravel()
	non_dc = k_mag.ravel() > 1e-8
	one_side = _canonical_half_plane_mask(k_flat_x, k_flat_y)

	nyquist = min(0.5 / max(dx_grid, 1e-9), 0.5 / max(dy_grid, 1e-9))
	k_min = max(0.0, float(peak_min_k_ratio)) * nyquist
	k_max_ratio_eff = float(peak_max_k_ratio)
	if k_max_ratio_eff <= 0.0:
		k_max_ratio_eff = float(np.clip(cutoff, 0.01, 0.49))
	k_max = max(k_min + 1e-6, k_max_ratio_eff * nyquist)
	search_mask = ((k_mag >= k_min) & (k_mag <= k_max)).ravel()
	search_idx = np.flatnonzero(search_mask & non_dc & one_side)
	if search_idx.size == 0:
		search_idx = np.flatnonzero(non_dc & one_side)

	if int(max_points) > 0 and x.size > int(max_points):
		sel = np.linspace(0, x.size - 1, int(max_points), dtype=np.int64)
		x_fit = x[sel]
		y_fit = y[sel]
		z_fit = z[sel]
	else:
		x_fit = x
		y_fit = y
		z_fit = z

	z_mean = float(np.mean(z_fit))
	z_centered = z_fit - z_mean

	lam = max(0.0, float(regularization))
	batch = max(8, int(k_batch_size))
	energy_flat = np.zeros(k_flat_x.size, dtype=np.float64)
	a_flat = np.zeros(k_flat_x.size, dtype=np.float64)
	b_flat = np.zeros(k_flat_x.size, dtype=np.float64)

	for start in range(0, search_idx.size, batch):
		idx = search_idx[start : start + batch]
		kx_b = k_flat_x[idx][None, :]
		ky_b = k_flat_y[idx][None, :]
		phase = 2.0 * np.pi * (x_fit[:, None] * kx_b + y_fit[:, None] * ky_b)
		cos_p = np.cos(phase)
		sin_p = np.sin(phase)

		cc = np.sum(cos_p * cos_p, axis=0) + lam
		ss = np.sum(sin_p * sin_p, axis=0) + lam
		cs = np.sum(cos_p * sin_p, axis=0)
		cz = np.sum(cos_p * z_centered[:, None], axis=0)
		sz = np.sum(sin_p * z_centered[:, None], axis=0)

		det = cc * ss - cs * cs
		valid = det > 1e-12
		a = np.zeros_like(det)
		b = np.zeros_like(det)
		a[valid] = (cz[valid] * ss[valid] - sz[valid] * cs[valid]) / det[valid]
		b[valid] = (sz[valid] * cc[valid] - cz[valid] * cs[valid]) / det[valid]

		amp2 = a * a + b * b
		# One sinusoid contributes variance A^2/2, where A^2=(a^2+b^2).
		energy_flat[idx] = 0.5 * amp2
		a_flat[idx] = a
		b_flat[idx] = b

	energy_search = energy_flat[search_idx]
	if energy_search.size == 0 or np.all(energy_search <= 0.0):
		peak_flat_idx = int(search_idx[0]) if search_idx.size > 0 else 0
	else:
		peak_flat_idx = int(search_idx[int(np.argmax(energy_search))])
	peak_kx = float(k_flat_x[peak_flat_idx])
	peak_ky = float(k_flat_y[peak_flat_idx])

	candidate = search_idx[energy_flat[search_idx] > 0.0]
	top_idx = np.array([], dtype=np.int64)
	if candidate.size > 0:
		n_top = max(1, int(top_components))
		sorted_idx = candidate[np.argsort(energy_flat[candidate])[::-1]]
		top_idx = sorted_idx[:n_top]

	# Global gain calibration: match reconstructed variance to fitted samples.
	if top_idx.size > 0:
		pred_fit = np.zeros_like(z_centered, dtype=np.float64)
		for idx in top_idx:
			phase_fit = 2.0 * np.pi * (k_flat_x[idx] * x_fit + k_flat_y[idx] * y_fit)
			pred_fit += a_flat[idx] * np.cos(phase_fit) + b_flat[idx] * np.sin(phase_fit)
		var_target = float(np.mean(z_centered * z_centered))
		var_pred = float(np.mean(pred_fit * pred_fit))
		if var_target > 0.0 and var_pred > 1e-12:
			gain = float(np.sqrt(var_target / var_pred))
			gain = float(np.clip(gain, 0.25, 4.0))
			a_flat *= gain
			b_flat *= gain
			energy_flat *= gain * gain

	grid_x, grid_y = np.meshgrid(x_centers, y_centers, indexing="ij")
	grid_centered = np.zeros_like(grid_x, dtype=np.float64)
	for idx in top_idx:
		phase_g = 2.0 * np.pi * (k_flat_x[idx] * grid_x + k_flat_y[idx] * grid_y)
		grid_centered += a_flat[idx] * np.cos(phase_g) + b_flat[idx] * np.sin(phase_g)

	grid_abs = (grid_centered + z_mean).astype(np.float32)
	# Return amplitude-like map A = sqrt(2E), where E is variance contribution.
	spectrum = np.sqrt(np.maximum(2.0 * energy_flat.reshape(kx.shape), 0.0)).astype(np.float32)
	return (
		grid_abs,
		spectrum,
		kx.astype(np.float32),
		ky.astype(np.float32),
		peak_kx,
		peak_ky,
	)
