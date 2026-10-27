#!/usr/bin/env python3
import argparse
import math
import os
import sys
from collections import deque

import numpy as np
import rosbag
import sensor_msgs.point_cloud2 as pc2

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PKG_SRC_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "src"))
if PKG_SRC_DIR not in sys.path:
	sys.path.insert(0, PKG_SRC_DIR)

from wave_reconstruction_method_fft import analyze_wave
from wave_reconstruction_preprocess import apply_prefilter_mad, preprocess_points
from wave_reconstruction_method_sig import compute_significant_wave_height


def parse_list(value, cast=float):
	if value is None:
		return None
	if isinstance(value, list):
		return [cast(v) for v in value]
	parts = [p.strip() for p in str(value).split(",") if p.strip()]
	return [cast(p) for p in parts]


def collect_gen_series(bag_path, topic_gen):
	series = []
	with rosbag.Bag(bag_path, "r") as bag:
		for topic, msg, t in bag.read_messages(topics=[topic_gen]):
			if not getattr(msg, "data", None) or len(msg.data) < 1:
				continue
			hs = float(msg.data[0])
			if math.isfinite(hs):
				series.append((t.to_sec(), hs))
	return series


def collect_best_frames(
	bag_path,
	topic_lidar,
	rotation_deg,
	x_min,
	x_max,
	prefilter_enable,
	prefilter_low,
	prefilter_high,
	prefilter_mad_enable,
	prefilter_mad_k,
	prefilter_fallback_enable,
):
	best_by_sec = {}
	with rosbag.Bag(bag_path, "r") as bag:
		for topic, msg, t in bag.read_messages(topics=[topic_lidar]):
			points = np.array(
				list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)),
				dtype=np.float32,
			)
			if points.size == 0:
				continue
			rotated, compensated, reason, _skips = preprocess_points(
				points,
				rotation_deg,
				x_min,
				x_max,
				False,
				False,
				None,
			)
			if rotated is None or reason != "ok":
				continue
			points_b = compensated if compensated is not None else rotated
			points_b, _reason_post, _skips_post = apply_prefilter_mad(
				points_b,
				prefilter_enable,
				prefilter_low,
				prefilter_high,
				prefilter_mad_enable,
				prefilter_mad_k,
				prefilter_fallback_enable,
			)
			if points_b is None:
				continue
			sec = int(t.to_sec())
			count = int(points_b.shape[0])
			prev = best_by_sec.get(sec)
			if prev is None or count > prev[0]:
				best_by_sec[sec] = (count, t.to_sec(), points_b)

	frames = []
	for _sec, (count, stamp, points) in sorted(best_by_sec.items(), key=lambda x: x[1][1]):
		frames.append({"count": count, "stamp": stamp, "points": points})
	return frames


def collect_all_frames(
	bag_path,
	topic_lidar,
	rotation_deg,
	x_min,
	x_max,
	prefilter_enable,
	prefilter_low,
	prefilter_high,
	prefilter_mad_enable,
	prefilter_mad_k,
	prefilter_fallback_enable,
):
	frames = []
	with rosbag.Bag(bag_path, "r") as bag:
		for topic, msg, t in bag.read_messages(topics=[topic_lidar]):
			points = np.array(
				list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)),
				dtype=np.float32,
			)
			if points.size == 0:
				continue
			rotated, compensated, reason, _skips = preprocess_points(
				points,
				rotation_deg,
				x_min,
				x_max,
				False,
				False,
				None,
			)
			if rotated is None or reason != "ok":
				continue
			points_b = compensated if compensated is not None else rotated
			points_b, _reason_post, _skips_post = apply_prefilter_mad(
				points_b,
				prefilter_enable,
				prefilter_low,
				prefilter_high,
				prefilter_mad_enable,
				prefilter_mad_k,
				prefilter_fallback_enable,
			)
			if points_b is None:
				continue
			frames.append({"count": int(points_b.shape[0]), "stamp": t.to_sec(), "points": points_b})
	return frames


def compute_grids(frames, grid_params):
	out = []
	height_history = deque(maxlen=1)
	for item in frames:
		points = item["points"]
		grid, _spectrum, _kx, _ky, _dir, _H, _Hspec, _T, _pkx, _pky, grid_mean, x_centers, y_centers, _stats = analyze_wave(
			points,
			grid_params["grid_res"],
			grid_params["adaptive_grid"],
			grid_params["adaptive_min_fill"],
			grid_params["adaptive_min_mean"],
			grid_params["adaptive_min_res"],
			grid_params["adaptive_bbox"],
			grid_params["adaptive_bbox_low_quantiles"],
			grid_params["adaptive_bbox_min_coverage"],
			grid_params["min_bbox_area"],
			grid_params["cutoff"],
			grid_params["fft_filter"],
			grid_params["peak_use_lp"],
			grid_params["peak_min_k_ratio"],
			grid_params["peak_max_k_ratio"],
			grid_params["peak_use_weighted"],
			grid_params["peak_energy_ratio"],
			grid_params["clip_low"],
			grid_params["clip_high"],
			grid_params["detrend"],
			grid_params["wave_height_source"],
			grid_params["wave_height_blend"],
			height_history,
			grid_params["height_filter"],
		)
		out.append(
			{
				"stamp": item["stamp"],
				"points": points,
				"grid": grid,
				"grid_mean": grid_mean,
				"x_centers": x_centers,
				"y_centers": y_centers,
			}
		)
	return out


def nearest_neighbor_pairs(gen_series, sig_series):
	sig_times = [t for t, _ in sig_series]
	sig_vals = [v for _, v in sig_series]
	idx = 0
	pairs = []
	for tg, hg in gen_series:
		while idx + 1 < len(sig_times) and sig_times[idx + 1] <= tg:
			idx += 1
		best_i = idx
		if idx + 1 < len(sig_times):
			if abs(sig_times[idx + 1] - tg) < abs(sig_times[idx] - tg):
				best_i = idx + 1
		pairs.append((hg, sig_vals[best_i]))
	return pairs


def eval_config(frames, gen_series, params, warmup):
	sig_series = []
	sig_probes = None
	tide_series = deque()
	amp_series = deque()

	for item in frames:
		Hs, _A, _tide, _n, sig_probes, tide_series, amp_series, _Hs_std, _sigma = compute_significant_wave_height(
			item["points"],
			item["grid"],
			item["grid_mean"],
			item["x_centers"],
			item["y_centers"],
			item["stamp"],
			sig_probes,
			tide_series,
			amp_series,
			params["sig_probe_mode"],
			params["sig_probe_step"],
			params["sig_voxel_size"],
			params["sig_max_probes"],
			params["sig_probe_use_grid"],
			params["sig_probe_use_gaussian"],
			params["sig_fusion_mode"],
			params["sig_fusion_weight"],
			params["sig_probe_radius"],
			params["sig_probe_sigma"],
			params["sig_probe_min_points"],
			params["sig_clip_low"],
			params["sig_clip_high"],
			params["sig_frame_stat"],
			params["sig_trim_ratio"],
			params["sig_outlier_method"],
			params["sig_outlier_k"],
			params["sig_top_fraction"],
			params["tide_window_sec"],
			params["sig_window_sec"],
		)
		if Hs is not None and math.isfinite(Hs):
			sig_series.append((float(item["stamp"]), float(Hs)))

	if not gen_series or not sig_series:
		return None
	cut_t = gen_series[0][0] + warmup
	gen_series = [(t, v) for t, v in gen_series if t >= cut_t]
	sig_series = [(t, v) for t, v in sig_series if t >= cut_t]
	if not gen_series or not sig_series:
		return None

	pairs = nearest_neighbor_pairs(gen_series, sig_series)
	errors = [p[1] - p[0] for p in pairs]
	mae = sum(abs(e) for e in errors) / len(errors)
	rmse = math.sqrt(sum(e * e for e in errors) / len(errors))
	return mae, rmse, len(pairs)


def main():
	ap = argparse.ArgumentParser()
	ap.add_argument("--bag", required=True)
	ap.add_argument("--topic-gen", default="/wave/summary_gen")
	ap.add_argument("--topic-lidar", default="/livox/lidar")
	ap.add_argument("--warmup", type=float, default=60.0)
	ap.add_argument("--use-all-frames", dest="use_all_frames", action="store_true")
	ap.add_argument("--best-frames", dest="use_all_frames", action="store_false")
	ap.add_argument("--rotation-deg", type=float, default=0.0)
	ap.add_argument("--x-min", type=float, default=8.0)
	ap.add_argument("--x-max", type=float, default=120.0)
	ap.add_argument("--prefilter-enable", action="store_true")
	ap.add_argument("--prefilter-low", type=float, default=0.0)
	ap.add_argument("--prefilter-high", type=float, default=100.0)
	ap.add_argument("--prefilter-mad-enable", action="store_true")
	ap.add_argument("--prefilter-mad-k", type=float, default=3.0)
	ap.add_argument("--prefilter-fallback-enable", action="store_true")
	ap.add_argument("--grid-res", type=int, default=128)
	ap.add_argument("--cutoff", type=float, default=0.12)
	ap.add_argument("--fft-filter", default="gaussian")
	ap.add_argument("--adaptive-grid", action="store_true")
	ap.add_argument("--adaptive-min-fill", type=float, default=0.25)
	ap.add_argument("--adaptive-min-mean", type=float, default=1.0)
	ap.add_argument("--adaptive-min-res", type=int, default=8)
	ap.add_argument("--adaptive-bbox", action="store_true")
	ap.add_argument("--adaptive-bbox-low-quantiles", default="1,2,5,10,15")
	ap.add_argument("--adaptive-bbox-min-coverage", type=float, default=0.7)
	ap.add_argument("--min-bbox-area", type=float, default=1.0)
	ap.add_argument("--peak-use-lp", action="store_true")
	ap.add_argument("--peak-min-k-ratio", type=float, default=0.02)
	ap.add_argument("--peak-max-k-ratio", type=float, default=-1.0)
	ap.add_argument("--peak-use-weighted", action="store_true")
	ap.add_argument("--peak-energy-ratio", type=float, default=0.5)
	ap.add_argument("--clip-low", type=float, default=0.0)
	ap.add_argument("--clip-high", type=float, default=100.0)
	ap.add_argument("--detrend", action="store_true")
	ap.add_argument("--height-filter", default="median")
	ap.add_argument("--wave-height-source", default="raw")
	ap.add_argument("--wave-height-blend", type=float, default=0.4)

	ap.add_argument("--sig-probe-mode", default="grid")
	ap.add_argument("--sig-probe-step", type=int, default=3)
	ap.add_argument("--sig-voxel-size", type=float, default=1.0)
	ap.add_argument("--sig-max-probes", type=int, default=400)
	ap.add_argument("--sig-probe-use-grid", dest="sig_probe_use_grid", action="store_true")
	ap.add_argument("--no-sig-probe-use-grid", dest="sig_probe_use_grid", action="store_false")
	ap.add_argument("--sig-probe-use-gaussian", dest="sig_probe_use_gaussian", action="store_true")
	ap.add_argument("--no-sig-probe-use-gaussian", dest="sig_probe_use_gaussian", action="store_false")
	ap.add_argument("--sig-fusion-mode", default="grid")
	ap.add_argument("--sig-fusion-weight", type=float, default=0.5)
	ap.add_argument("--sig-probe-radius", type=float, default=1.0)
	ap.add_argument("--sig-probe-sigma", type=float, default=0.5)
	ap.add_argument("--sig-probe-min-points", type=int, default=6)
	ap.add_argument("--sig-clip-low", type=float, default=2.0)
	ap.add_argument("--sig-clip-high", type=float, default=98.0)
	ap.add_argument("--sig-frame-stat", default="trimmed")
	ap.add_argument("--sig-trim-ratio", type=float, default=0.1)
	ap.add_argument("--sig-outlier-method", default="mad")
	ap.add_argument("--sig-outlier-k", type=float, default=3.0)
	ap.add_argument("--sig-top-fraction", type=float, default=0.333)
	ap.add_argument("--tide-window-sec", type=float, default=300.0)
	ap.add_argument("--sig-window-sec", type=float, default=300.0)

	ap.add_argument("--search-fusion-modes", default=None)
	ap.add_argument("--search-fusion-weights", default=None)
	ap.add_argument("--search-frame-stats", default=None)
	ap.add_argument("--search-trim-ratios", default=None)
	ap.add_argument("--search-outlier-ks", default=None)

	ap.set_defaults(
		use_all_frames=True,
		adaptive_grid=True,
		adaptive_bbox=True,
		peak_use_lp=True,
		peak_use_weighted=True,
		sig_probe_use_grid=True,
		sig_probe_use_gaussian=False,
	)
	args = ap.parse_args()

	gen_series = collect_gen_series(args.bag, args.topic_gen)
	if not gen_series:
		print("No generator samples found.")
		return
	if args.use_all_frames:
		frames = collect_all_frames(
			args.bag,
			args.topic_lidar,
			args.rotation_deg,
			args.x_min,
			args.x_max,
			args.prefilter_enable,
			args.prefilter_low,
			args.prefilter_high,
			args.prefilter_mad_enable,
			args.prefilter_mad_k,
			args.prefilter_fallback_enable,
		)
	else:
		frames = collect_best_frames(
			args.bag,
			args.topic_lidar,
			args.rotation_deg,
			args.x_min,
			args.x_max,
			args.prefilter_enable,
			args.prefilter_low,
			args.prefilter_high,
			args.prefilter_mad_enable,
			args.prefilter_mad_k,
			args.prefilter_fallback_enable,
		)
	if not frames:
		print("No valid lidar frames found.")
		return

	grid_params = {
		"grid_res": args.grid_res,
		"adaptive_grid": args.adaptive_grid,
		"adaptive_min_fill": args.adaptive_min_fill,
		"adaptive_min_mean": args.adaptive_min_mean,
		"adaptive_min_res": args.adaptive_min_res,
		"adaptive_bbox": args.adaptive_bbox,
		"adaptive_bbox_low_quantiles": parse_list(args.adaptive_bbox_low_quantiles, float),
		"adaptive_bbox_min_coverage": args.adaptive_bbox_min_coverage,
		"min_bbox_area": args.min_bbox_area,
		"cutoff": args.cutoff,
		"fft_filter": args.fft_filter,
		"peak_use_lp": args.peak_use_lp,
		"peak_min_k_ratio": args.peak_min_k_ratio,
		"peak_max_k_ratio": args.peak_max_k_ratio,
		"peak_use_weighted": args.peak_use_weighted,
		"peak_energy_ratio": args.peak_energy_ratio,
		"clip_low": args.clip_low,
		"clip_high": args.clip_high,
		"detrend": args.detrend,
		"wave_height_source": args.wave_height_source,
		"wave_height_blend": args.wave_height_blend,
		"height_filter": args.height_filter,
	}

	frames = compute_grids(frames, grid_params)

	fusion_modes = parse_list(args.search_fusion_modes, str) or [args.sig_fusion_mode]
	fusion_weights = parse_list(args.search_fusion_weights, float) or [args.sig_fusion_weight]
	frame_stats = parse_list(args.search_frame_stats, str) or [args.sig_frame_stat]
	trim_ratios = parse_list(args.search_trim_ratios, float) or [args.sig_trim_ratio]
	outlier_ks = parse_list(args.search_outlier_ks, float) or [args.sig_outlier_k]

	results = []
	for mode in fusion_modes:
		for w in fusion_weights:
			for stat in frame_stats:
				for tr in trim_ratios:
					for ok in outlier_ks:
						params = {
								"sig_probe_mode": args.sig_probe_mode,
								"sig_probe_step": args.sig_probe_step,
								"sig_voxel_size": args.sig_voxel_size,
								"sig_max_probes": args.sig_max_probes,
								"sig_probe_use_grid": args.sig_probe_use_grid,
								"sig_probe_use_gaussian": args.sig_probe_use_gaussian,
								"sig_fusion_mode": mode,
								"sig_fusion_weight": w,
								"sig_probe_radius": args.sig_probe_radius,
								"sig_probe_sigma": args.sig_probe_sigma,
								"sig_probe_min_points": args.sig_probe_min_points,
								"sig_clip_low": args.sig_clip_low,
								"sig_clip_high": args.sig_clip_high,
								"sig_frame_stat": stat,
								"sig_trim_ratio": tr,
								"sig_outlier_method": args.sig_outlier_method,
								"sig_outlier_k": ok,
								"sig_top_fraction": args.sig_top_fraction,
								"tide_window_sec": args.tide_window_sec,
								"sig_window_sec": args.sig_window_sec,
						}
						res = eval_config(frames, gen_series, params, args.warmup)
						if res is None:
							continue
						mae, rmse, n = res
						results.append((rmse, mae, n, params))

	if not results:
		print("No valid results.")
		return
	results.sort(key=lambda x: x[0])
	print("Top configs (by RMSE):")
	for rmse, mae, n, params in results[:5]:
		print(
			"RMSE=%.4f MAE=%.4f n=%d | fusion=%s w=%.2f stat=%s trim=%.2f k=%.2f"
			% (
				rmse,
				mae,
				n,
				params["sig_fusion_mode"],
				params["sig_fusion_weight"],
				params["sig_frame_stat"],
				params["sig_trim_ratio"],
				params["sig_outlier_k"],
			)
		)


if __name__ == "__main__":
	main()
