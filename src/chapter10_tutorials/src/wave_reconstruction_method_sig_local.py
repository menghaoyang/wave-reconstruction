"""局部中位基准 + 分带跨帧时序的实验 SIG 算法。"""

from collections import deque
from typing import Deque, Dict, List, Optional, Tuple

import numpy as np
from std_msgs.msg import Float32MultiArray, MultiArrayDimension


SigLocalState = Dict[str, object]


def _trim_window(series: Deque, cutoff_t: float) -> None:
	while series and float(series[0][0]) < cutoff_t:
		series.popleft()


def _split_x_band_masks(
	points: np.ndarray,
	n_bands: int,
	x_bounds: Optional[Tuple[float, float]] = None,
) -> Tuple[np.ndarray, ...]:
	if points is None or points.size == 0:
		return tuple()
	x_all = np.asarray(points[:, 0], dtype=float)
	finite = np.isfinite(x_all)
	if not np.any(finite):
		return tuple()
	if x_bounds is not None:
		x_min = float(x_bounds[0])
		x_max = float(x_bounds[1])
	else:
		x_min = float(np.min(x_all[finite]))
		x_max = float(np.max(x_all[finite]))
	if x_max - x_min <= 1e-6:
		return (finite.copy(),)
	edges = np.linspace(x_min, x_max, max(2, int(n_bands) + 1), dtype=float)
	masks = []
	for idx in range(edges.size - 1):
		left = edges[idx]
		right = edges[idx + 1]
		if idx == edges.size - 2:
			mask = finite & (x_all >= left) & (x_all <= right)
		else:
			mask = finite & (x_all >= left) & (x_all < right)
		masks.append(mask)
	return tuple(masks)


def _uniform_band_weights(n_bands: int) -> np.ndarray:
	count = max(1, int(n_bands))
	return np.full(count, 1.0 / float(count), dtype=float)


def _try_normalize_expected_band_weights(expected_band_weights, n_bands: int) -> Optional[np.ndarray]:
	count = max(1, int(n_bands))
	if expected_band_weights is None:
		return None
	try:
		vals = np.asarray([float(v) for v in expected_band_weights], dtype=float)
	except Exception:
		return None
	if vals.size != count:
		return None
	vals = np.where(np.isfinite(vals) & (vals > 0.0), vals, 0.0)
	if float(np.sum(vals)) <= 1e-9:
		return None
	return vals / float(np.sum(vals))


def _update_online_expected_band_weights(
	state: SigLocalState,
	band_levels: List[Optional[Tuple[float, float, float, int]]],
	t_now: float,
	n_bands: int,
	freeze_window_sec: float,
	freeze_std_thresh: float,
	freeze_drift_thresh: float,
	unfreeze_window_sec: float,
	unfreeze_drift_thresh: float,
	online_window_sec: float,
) -> np.ndarray:
	count = max(1, int(n_bands))
	stored = _try_normalize_expected_band_weights(state.get("expected_band_weights_online"), count)
	counts = np.zeros(count, dtype=float)
	valid_band_count = 0
	for idx in range(min(count, len(band_levels))):
		levels = band_levels[idx]
		if levels is None:
			continue
		band_count = max(0.0, float(levels[3]))
		counts[idx] = band_count
		if band_count > 0.0:
			valid_band_count += 1
	target = _try_normalize_expected_band_weights(counts.tolist(), count)
	if stored is None:
		stored = target if target is not None else _uniform_band_weights(count)
	min_valid_bands = min(count, max(1, int(np.ceil(float(count) * 0.67))))
	should_update = target is not None and (
		state.get("expected_band_weights_online_t") is None or valid_band_count >= min_valid_bands
	)
	if bool(state.get("expected_band_weights_online_frozen", False)):
		frozen = _try_normalize_expected_band_weights(state.get("expected_band_weights_online_frozen_value"), count)
		if frozen is not None:
			state["expected_band_weights_online"] = frozen
			if should_update:
				thaw_history = state["expected_band_weights_online_thaw_history"]
				thaw_history.append((float(t_now), target.copy()))
				thaw_cutoff = float(t_now) - max(10.0, float(unfreeze_window_sec))
				_trim_window(thaw_history, thaw_cutoff)
				history = list(thaw_history)
				if len(history) >= 6:
					weights_hist = np.asarray([np.asarray(vals, dtype=float) for _ts, vals in history], dtype=float)
					mean_target = np.mean(weights_hist, axis=0)
					max_drift_from_frozen = float(np.max(np.abs(mean_target - frozen)))
					if max_drift_from_frozen >= max(1e-6, float(unfreeze_drift_thresh)):
						state["expected_band_weights_online_frozen"] = False
						state["expected_band_weights_online_frozen_value"] = None
						state["expected_band_weights_online_history"].clear()
						state["expected_band_weights_online_thaw_history"].clear()
						state["expected_band_weights_online_start_t"] = float(t_now)
						state["expected_band_weights_online_t"] = None
						stored = mean_target / max(float(np.sum(mean_target)), 1e-9)
						state["expected_band_weights_online"] = stored
					else:
						return frozen
				else:
					return frozen
			else:
				return frozen
	if should_update:
		last_t = state.get("expected_band_weights_online_t")
		start_t = state.get("expected_band_weights_online_start_t")
		if start_t is None or not np.isfinite(float(start_t)):
			state["expected_band_weights_online_start_t"] = float(t_now)
			start_t = float(t_now)
		if last_t is None or not np.isfinite(float(last_t)):
			stored = target
		else:
			dt = max(0.0, float(t_now) - float(last_t))
			tau = max(10.0, float(online_window_sec))
			alpha = 1.0 - float(np.exp(-dt / tau))
			alpha = min(1.0, max(0.01, alpha))
			stored = (1.0 - alpha) * stored + alpha * target
			stored = stored / max(float(np.sum(stored)), 1e-9)
		state["expected_band_weights_online_t"] = float(t_now)
		state["expected_band_weights_online_history"].append((float(t_now), stored.copy()))
		freeze_cutoff = float(t_now) - max(10.0, float(freeze_window_sec))
		_trim_window(state["expected_band_weights_online_history"], freeze_cutoff)
		history = list(state["expected_band_weights_online_history"])
		elapsed_sec = max(0.0, float(t_now) - float(start_t))
		if len(history) >= 6 and elapsed_sec >= max(float(online_window_sec), float(freeze_window_sec)):
			weights_hist = np.asarray([np.asarray(vals, dtype=float) for _ts, vals in history], dtype=float)
			mid = max(1, weights_hist.shape[0] // 2)
			first_mean = np.mean(weights_hist[:mid, :], axis=0)
			second_mean = np.mean(weights_hist[mid:, :], axis=0)
			max_std = float(np.max(np.std(weights_hist, axis=0)))
			max_drift = float(np.max(np.abs(second_mean - first_mean)))
			if max_std <= max(1e-6, float(freeze_std_thresh)) and max_drift <= max(1e-6, float(freeze_drift_thresh)):
				frozen = second_mean / max(float(np.sum(second_mean)), 1e-9)
				state["expected_band_weights_online"] = frozen
				state["expected_band_weights_online_frozen"] = True
				state["expected_band_weights_online_frozen_value"] = frozen.copy()
				return frozen
	state["expected_band_weights_online"] = stored
	return stored


def _ensure_state(state: Optional[SigLocalState], n_bands: int) -> SigLocalState:
	if not isinstance(state, dict):
		state = {}
	state_n_bands = int(state.get("n_bands", -1))
	if state_n_bands != int(n_bands):
		state = {
			"n_bands": int(n_bands),
			"tide_series": deque(),
			"frame_amp_series": deque(),
			"band_upper_series": [deque() for _ in range(max(1, int(n_bands)))],
			"band_lower_series": [deque() for _ in range(max(1, int(n_bands)))],
			"band_count_series": [deque() for _ in range(max(1, int(n_bands)))],
			"expected_band_weights_online": _uniform_band_weights(n_bands),
			"expected_band_weights_online_t": None,
			"expected_band_weights_online_start_t": None,
			"expected_band_weights_online_history": deque(),
			"expected_band_weights_online_thaw_history": deque(),
			"expected_band_weights_online_frozen": False,
			"expected_band_weights_online_frozen_value": None,
		}
	return state


def _effective_band_min_points(total_points: int, n_bands: int, band_min_points: int) -> int:
	if total_points <= 0:
		return max(1, int(band_min_points))
	adaptive = int(np.floor(float(total_points) / max(1, int(n_bands))))
	adaptive = max(3, adaptive)
	return max(3, min(int(band_min_points), adaptive))


def _flatten_scalar_window(frame_series: Deque) -> np.ndarray:
	if not frame_series:
		return np.array([], dtype=float)
	vals = np.asarray([float(v) for _t, v in frame_series], dtype=float)
	return vals[np.isfinite(vals)]


def _compute_frame_band_levels(
	points: np.ndarray,
	n_bands: int,
	band_min_points: int,
	frame_min_points: int,
	top_fraction: float,
	x_bounds: Optional[Tuple[float, float]] = None,
) -> Tuple[Optional[float], List[Optional[Tuple[float, float, float, int]]], int, int]:
	if points is None or points.size == 0:
		return None, [], 0, 0
	xyz = np.asarray(points[:, :3], dtype=float)
	finite = np.all(np.isfinite(xyz), axis=1)
	xyz = xyz[finite]
	if xyz.size == 0:
		return None, [], 0, 0
	total_points = int(xyz.shape[0])
	if total_points < max(3, int(frame_min_points)):
		return None, [None] * max(1, int(n_bands)), 0, total_points
	bands = _split_x_band_masks(xyz, max(1, int(n_bands)), x_bounds=x_bounds)
	if not bands:
		return None, [None] * max(1, int(n_bands)), 0, total_points
	effective_min = _effective_band_min_points(total_points, len(bands), band_min_points)
	frac = min(0.5, max(0.1, float(top_fraction)))
	band_levels: List[Optional[Tuple[float, float, float, int]]] = []
	baselines = []
	valid_bands = 0
	for band_mask in bands:
		if band_mask.size == 0 or (not np.any(band_mask)):
			band_levels.append(None)
			continue
		z_band = np.asarray(xyz[band_mask, 2], dtype=float)
		z_band = z_band[np.isfinite(z_band)]
		if z_band.size < effective_min:
			band_levels.append(None)
			continue
		baseline = float(np.median(z_band))
		n_top = max(1, int(np.ceil(z_band.size * frac)))
		z_sorted = np.sort(z_band)
		upper = float(np.mean(z_sorted[-n_top:]))
		lower = float(np.mean(z_sorted[:n_top]))
		band_levels.append((baseline, upper, lower, int(z_band.size)))
		baselines.append(baseline)
		valid_bands += 1
	if not baselines:
		return None, band_levels, 0, total_points
	frame_tide = float(np.median(np.asarray(baselines, dtype=float)))
	return frame_tide, band_levels, valid_bands, total_points


def _compute_band_temporal_amp(
	upper_series: Deque,
	lower_series: Deque,
	t_now: float,
	window_sec: float,
	min_frames: int,
	top_fraction: float,
) -> Optional[float]:
	cutoff = t_now - max(1.0, float(window_sec))
	_trim_window(upper_series, cutoff)
	_trim_window(lower_series, cutoff)
	upper_vals = _flatten_scalar_window(upper_series)
	lower_vals = _flatten_scalar_window(lower_series)
	n = min(upper_vals.size, lower_vals.size)
	if n < max(3, int(min_frames)):
		return None
	frac = min(0.5, max(0.1, float(top_fraction)))
	n_top = max(1, int(np.ceil(n * frac)))
	upper_env = float(np.mean(np.sort(upper_vals)[-n_top:]))
	lower_env = float(np.mean(np.sort(lower_vals)[:n_top]))
	band_amp = 0.5 * (upper_env - lower_env)
	if (not np.isfinite(band_amp)) or band_amp <= 0.0:
		return None
	return band_amp


def _compute_band_window_stats(
	upper_series: Deque,
	lower_series: Deque,
	t_now: float,
	window_sec: float,
	min_frames: int,
	top_fraction: float,
) -> Optional[Tuple[float, float, float, int]]:
	cutoff = t_now - max(1.0, float(window_sec))
	upper_vals = np.asarray([float(v) for _t, v in upper_series if float(_t) >= cutoff], dtype=float)
	lower_vals = np.asarray([float(v) for _t, v in lower_series if float(_t) >= cutoff], dtype=float)
	upper_vals = upper_vals[np.isfinite(upper_vals)]
	lower_vals = lower_vals[np.isfinite(lower_vals)]
	n = min(upper_vals.size, lower_vals.size)
	if n < max(1, int(min_frames)):
		return None
	frac = min(0.5, max(0.1, float(top_fraction)))
	n_top = max(1, int(np.ceil(n * frac)))
	upper_env = float(np.mean(np.sort(upper_vals)[-n_top:]))
	lower_env = float(np.mean(np.sort(lower_vals)[:n_top]))
	band_amp = 0.5 * (upper_env - lower_env)
	if (not np.isfinite(band_amp)) or band_amp <= 0.0:
		return None
	return upper_env, lower_env, band_amp, int(n)


def _compute_count_window_stats(
	count_series: Deque,
	t_now: float,
	window_sec: float,
	min_frames: int,
) -> Optional[Tuple[float, int]]:
	cutoff = t_now - max(1.0, float(window_sec))
	vals = np.asarray([float(v) for _t, v in count_series if float(_t) >= cutoff], dtype=float)
	vals = vals[np.isfinite(vals)]
	if vals.size < max(1, int(min_frames)):
		return None
	return float(np.mean(vals)), int(vals.size)


def update_and_publish_local_significant_wave_height(
	points: np.ndarray,
	stamp,
	state: Optional[SigLocalState],
	sig_local_n_bands: int,
	sig_local_band_min_points: int,
	sig_local_frame_min_points: int,
	sig_local_series_min_frames: int,
	sig_local_top_fraction: float,
	sig_local_front_band_correct_enable: bool,
	sig_local_front_band_count: int,
	sig_local_front_band_recent_amp_min: float,
	sig_local_front_band_count_beta: float,
	sig_local_front_band_count_gain_max: float,
	sig_local_front_band_lift_alpha: float,
	sig_local_band_x_min: float,
	sig_local_band_x_max: float,
	sig_local_expected_band_weights,
	sig_local_expected_band_online_freeze_window_sec: float,
	sig_local_expected_band_online_freeze_std_thresh: float,
	sig_local_expected_band_online_freeze_drift_thresh: float,
	sig_local_expected_band_online_unfreeze_window_sec: float,
	sig_local_expected_band_online_unfreeze_drift_thresh: float,
	sig_local_expected_band_online_window_sec: float,
	tide_window_sec: float,
	sig_window_sec: float,
	pub_params_sig_local,
	pub_sig_local_diagnostics=None,
	publish: bool = True,
) -> Tuple[SigLocalState, Optional[float]]:
	state = _ensure_state(state, sig_local_n_bands)
	if points is None or points.size == 0:
		return state, None

	t_now_raw = float(stamp.to_sec()) if hasattr(stamp, "to_sec") else float(stamp)
	t_now = float(int(t_now_raw))
	x_bounds = None
	if np.isfinite(sig_local_band_x_min) and np.isfinite(sig_local_band_x_max) and float(sig_local_band_x_max) > float(sig_local_band_x_min):
		x_bounds = (float(sig_local_band_x_min), float(sig_local_band_x_max))
	frame_tide, band_levels, valid_bands, total_points = _compute_frame_band_levels(
		points,
		sig_local_n_bands,
		sig_local_band_min_points,
		sig_local_frame_min_points,
		sig_local_top_fraction,
		x_bounds,
	)
	if frame_tide is None:
		return state, None
	online_expected_band_weights = _update_online_expected_band_weights(
		state,
		band_levels,
		t_now,
		sig_local_n_bands,
		sig_local_expected_band_online_freeze_window_sec,
		sig_local_expected_band_online_freeze_std_thresh,
		sig_local_expected_band_online_freeze_drift_thresh,
		sig_local_expected_band_online_unfreeze_window_sec,
		sig_local_expected_band_online_unfreeze_drift_thresh,
		sig_local_expected_band_online_window_sec,
	)
	configured_expected_band_weights = _try_normalize_expected_band_weights(
		sig_local_expected_band_weights,
		sig_local_n_bands,
	)
	expected_band_weights = configured_expected_band_weights if configured_expected_band_weights is not None else online_expected_band_weights

	tide_series = state["tide_series"]
	frame_amp_series = state["frame_amp_series"]
	band_upper_series = state["band_upper_series"]
	band_lower_series = state["band_lower_series"]
	band_count_series = state["band_count_series"]

	tide_series.append((t_now, float(frame_tide)))
	_trim_window(tide_series, t_now - max(1.0, float(tide_window_sec)))
	tide_vals = _flatten_scalar_window(tide_series)
	if tide_vals.size == 0:
		return state, None
	tide_level = float(np.mean(tide_vals))

	raw_band_amps = []
	band_recent_amps = []
	band_recent_counts = []
	band_meta = []
	recent_window_sec = max(10.0, min(float(sig_window_sec), 60.0))
	for idx, levels in enumerate(band_levels):
		if levels is None:
			band_meta.append((idx, 0.0, float("nan"), float("nan"), float("nan"), float("nan"), float("nan"), float("nan"), float("nan"), float("nan"), float("nan"), float("nan")))
			continue
		_base, upper, lower, band_count = levels
		band_upper_series[idx].append((t_now, float(upper)))
		band_lower_series[idx].append((t_now, float(lower)))
		band_count_series[idx].append((t_now, float(band_count)))
		long_stats = _compute_band_window_stats(
			band_upper_series[idx],
			band_lower_series[idx],
			t_now,
			sig_window_sec,
			sig_local_series_min_frames,
			sig_local_top_fraction,
		)
		recent_stats = _compute_band_window_stats(
			band_upper_series[idx],
			band_lower_series[idx],
			t_now,
			recent_window_sec,
			max(3, min(int(sig_local_series_min_frames), 8)),
			sig_local_top_fraction,
		)
		recent_count_stats = _compute_count_window_stats(
			band_count_series[idx],
			t_now,
			recent_window_sec,
			max(3, min(int(sig_local_series_min_frames), 8)),
		)
		if long_stats is None:
			band_meta.append((idx, float(len(band_upper_series[idx])), float("nan"), float("nan"), float("nan"), float("nan"), float("nan"), float("nan"), float("nan"), float("nan"), float("nan"), float("nan")))
			continue
		long_upper, long_lower, band_amp, long_count = long_stats
		recent_amp = float("nan")
		recent_count = float("nan")
		compression_ratio = float("nan")
		if recent_stats is not None:
			recent_upper, recent_lower, recent_amp, _recent_count = recent_stats
			compression_ratio = float(band_amp / max(recent_amp, 1e-6)) if np.isfinite(recent_amp) and recent_amp > 0.0 else float("nan")
		else:
			recent_upper = float("nan")
			recent_lower = float("nan")
		if recent_count_stats is not None:
			recent_count, _count_frames = recent_count_stats
		raw_band_amps.append(float(band_amp))
		band_recent_amps.append(float(recent_amp))
		band_recent_counts.append(float(recent_count))
		band_meta.append((
			idx,
			float(long_count),
			float(long_upper),
			float(long_lower),
			float(band_amp),
			float(recent_upper),
			float(recent_lower),
			float(compression_ratio),
			float(recent_count),
			float("nan"),
			float("nan"),
			float("nan"),
		))
	if not raw_band_amps:
		return state, None

	band_amps = []
	band_weights = []
	diag_vals = []
	global_anchor = float(np.max(np.asarray(raw_band_amps, dtype=float))) if raw_band_amps else float("nan")
	total_recent_count = float(np.sum(np.asarray([v for v in band_recent_counts if np.isfinite(v) and v > 0.0], dtype=float))) if any(np.isfinite(v) and v > 0.0 for v in band_recent_counts) else float("nan")
	front_band_count = max(0, int(sig_local_front_band_count))
	configured_expected_band_weights_arr = configured_expected_band_weights if configured_expected_band_weights is not None else np.full(int(sig_local_n_bands), np.nan, dtype=float)
	online_frozen_flag = 1.0 if bool(state.get("expected_band_weights_online_frozen", False)) else 0.0
	for meta_idx, meta in enumerate(band_meta):
		(
			band_idx,
			long_count,
			long_upper,
			long_lower,
			raw_band_amp,
			recent_upper,
			recent_lower,
			compression_ratio,
			recent_count,
			_corrected_amp,
			correction_gain,
			coverage_ratio,
		) = meta
		if not np.isfinite(raw_band_amp):
			online_expected_weight = float(online_expected_band_weights[int(band_idx)]) if int(band_idx) < online_expected_band_weights.size else float("nan")
			configured_expected_weight = float(configured_expected_band_weights_arr[int(band_idx)]) if int(band_idx) < configured_expected_band_weights_arr.size else float("nan")
			diag_vals.extend([float(band_idx), float(long_count), float(long_upper), float(long_lower), float(raw_band_amp), float(recent_upper), float(recent_lower), float(compression_ratio), float(recent_count), float("nan"), float("nan"), float("nan"), float("nan"), float(online_expected_weight), float(configured_expected_weight), float(online_frozen_flag)])
			continue
		corrected_amp = float(raw_band_amp)
		correction_gain = 1.0
		coverage_ratio = float("nan")
		effective_expected_weight = float(expected_band_weights[int(band_idx)]) if int(band_idx) < expected_band_weights.size else float("nan")
		online_expected_weight = float(online_expected_band_weights[int(band_idx)]) if int(band_idx) < online_expected_band_weights.size else float("nan")
		configured_expected_weight = float(configured_expected_band_weights_arr[int(band_idx)]) if int(band_idx) < configured_expected_band_weights_arr.size else float("nan")
		recent_amp = band_recent_amps[meta_idx] if meta_idx < len(band_recent_amps) else float("nan")
		recent_count = band_recent_counts[meta_idx] if meta_idx < len(band_recent_counts) else float("nan")
		if (
			sig_local_front_band_correct_enable
			and int(band_idx) < front_band_count
			and np.isfinite(total_recent_count)
			and total_recent_count > 1e-6
			and np.isfinite(recent_count)
			and recent_count > 0.0
		):
			expected_count = float(total_recent_count * expected_band_weights[int(band_idx)]) if int(band_idx) < expected_band_weights.size else float("nan")
			if np.isfinite(expected_count) and expected_count > 1e-6:
				coverage_ratio = float(recent_count / expected_count)
				effective_coverage_ratio = float(np.clip(coverage_ratio, 1e-3, 1.0))
				count_gain = float(min(float(sig_local_front_band_count_gain_max), effective_coverage_ratio ** (-float(sig_local_front_band_count_beta))))
			else:
				count_gain = 1.0
			corrected_amp = float(min(global_anchor if np.isfinite(global_anchor) else raw_band_amp * count_gain, raw_band_amp * count_gain))
			correction_gain = float(corrected_amp / max(raw_band_amp, 1e-6))
		if (
			sig_local_front_band_correct_enable
			and int(band_idx) < front_band_count
			and np.isfinite(global_anchor)
			and np.isfinite(recent_amp)
			and float(recent_amp) >= float(sig_local_front_band_recent_amp_min)
			and global_anchor > corrected_amp
		):
			corrected_amp = float(corrected_amp + float(sig_local_front_band_lift_alpha) * (global_anchor - corrected_amp))
			correction_gain = float(corrected_amp / max(raw_band_amp, 1e-6))
		band_amps.append(corrected_amp)
		band_weights.append(float(long_count) if np.isfinite(long_count) and long_count > 0.0 else 1.0)
		diag_vals.extend([
			float(band_idx),
			float(long_count),
			float(long_upper),
			float(long_lower),
			float(raw_band_amp),
			float(recent_upper),
			float(recent_lower),
			float(compression_ratio),
			float(recent_count),
			float(corrected_amp),
			float(correction_gain),
			float(coverage_ratio),
			float(effective_expected_weight),
			float(online_expected_weight),
			float(configured_expected_weight),
			float(online_frozen_flag),
		])

	band_amps_arr = np.asarray(band_amps, dtype=float)
	band_weights_arr = np.asarray(band_weights, dtype=float)
	order = np.argsort(band_amps_arr)[::-1]
	n_band_top = max(1, int(np.ceil(band_amps_arr.size * 0.67)))
	keep = order[:n_band_top]
	frame_amp = float(np.average(band_amps_arr[keep], weights=band_weights_arr[keep]))
	frame_amp_series.append((t_now, float(frame_amp)))
	_trim_window(frame_amp_series, t_now - max(1.0, float(sig_window_sec)))
	frame_amp_vals = _flatten_scalar_window(frame_amp_series)
	if frame_amp_vals.size == 0:
		return state, None

	frac = min(0.5, max(0.1, float(sig_local_top_fraction)))
	n_top = max(1, int(np.ceil(frame_amp_vals.size * frac)))
	A_sig = float(np.mean(np.sort(frame_amp_vals)[-n_top:]))
	Hs = 2.0 * A_sig
	if publish:
		msg = Float32MultiArray()
		msg.layout.dim = [
			MultiArrayDimension(label="Hs_sig_local_m,A_sig_local_m,tide_m,valid_bands,n_points", size=5, stride=5)
		]
		msg.data = [float(Hs), float(A_sig), float(tide_level), float(valid_bands), float(total_points)]
		pub_params_sig_local.publish(msg)
		if pub_sig_local_diagnostics is not None:
			diag_msg = Float32MultiArray()
			diag_msg.layout.dim = [
				MultiArrayDimension(label="Hs_sig_local_m,A_sig_local_m,tide_m,valid_bands,n_points", size=5, stride=5),
				MultiArrayDimension(label="band_idx,long_count,long_upper,long_lower,long_amp,recent_upper,recent_lower,compression_ratio,recent_count,corrected_amp,correction_gain,coverage_ratio,effective_expected_weight,online_expected_weight,configured_expected_weight,online_frozen_flag", size=16, stride=16),
			]
			diag_msg.data = [float(Hs), float(A_sig), float(tide_level), float(valid_bands), float(total_points)] + diag_vals
			pub_sig_local_diagnostics.publish(diag_msg)
	return state, float(Hs)