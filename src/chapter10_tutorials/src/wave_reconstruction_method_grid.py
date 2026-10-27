from typing import Tuple

import numpy as np


def _gaussian_kernel(size: int, sigma: float) -> np.ndarray:
	size = max(3, int(size) | 1)
	sigma = max(1e-3, float(sigma))
	ax = np.linspace(-(size - 1) / 2.0, (size - 1) / 2.0, size)
	kernel = np.exp(-0.5 * (ax / sigma) ** 2)
	kernel = np.outer(kernel, kernel)
	kernel /= np.sum(kernel)
	return kernel.astype(np.float32)


def _convolve2d(data: np.ndarray, kernel: np.ndarray) -> np.ndarray:
	pad_x = kernel.shape[0] // 2
	pad_y = kernel.shape[1] // 2
	padded = np.pad(data, ((pad_x, pad_x), (pad_y, pad_y)), mode="reflect")
	out = np.empty_like(data, dtype=np.float32)
	for i in range(out.shape[0]):
		for j in range(out.shape[1]):
			window = padded[i:i + kernel.shape[0], j:j + kernel.shape[1]]
			out[i, j] = float(np.sum(window * kernel))
	return out


def reconstruct_surface(grid_raw: np.ndarray, gaussian_kernel: int, gaussian_sigma: float) -> np.ndarray:
	mask = ~np.isnan(grid_raw)
	if not np.any(mask):
		return np.zeros_like(grid_raw, dtype=np.float32)
	filled = np.where(mask, grid_raw, 0.0).astype(np.float32)
	kernel = _gaussian_kernel(gaussian_kernel, gaussian_sigma)
	convolved = _convolve2d(filled, kernel)
	weight = _convolve2d(mask.astype(np.float32), kernel)
	with np.errstate(invalid="ignore"):
		smoothed = np.divide(
			convolved,
			weight,
			out=np.full_like(convolved, np.nan, dtype=np.float32),
			where=weight > 1e-6,
		)
	fallback = float(np.nanmean(grid_raw)) if np.isfinite(np.nanmean(grid_raw)) else 0.0
	return np.where(np.isnan(smoothed), fallback, smoothed).astype(np.float32)
