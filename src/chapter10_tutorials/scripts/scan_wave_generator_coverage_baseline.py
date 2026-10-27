#!/usr/bin/env python3
import argparse
import csv
import math
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def sample_gaussian_points(
    seed: int,
    n_points: int,
    length_x: float,
    width_y: float,
    center: Tuple[float, float],
    std: Tuple[float, float],
) -> Tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    xs_parts: List[np.ndarray] = []
    ys_parts: List[np.ndarray] = []
    total = 0
    while total < n_points:
        batch = max(32, int((n_points - total) * 1.6))
        xs = rng.normal(center[0], std[0], batch).astype(np.float32)
        ys = rng.normal(center[1], std[1], batch).astype(np.float32)
        mask = (
            (xs >= 0.0)
            & (xs <= length_x)
            & (ys >= -width_y / 2.0)
            & (ys <= width_y / 2.0)
        )
        if np.any(mask):
            xs_parts.append(xs[mask])
            ys_parts.append(ys[mask])
            total = int(sum(arr.size for arr in xs_parts))
    xs_out = np.concatenate(xs_parts)[:n_points]
    ys_out = np.concatenate(ys_parts)[:n_points]
    return xs_out.astype(np.float32), ys_out.astype(np.float32)


def split_fixed_x_bands(x_vals: np.ndarray, n_bands: int, x_min: float, x_max: float) -> List[np.ndarray]:
    edges = np.linspace(float(x_min), float(x_max), max(2, int(n_bands) + 1), dtype=float)
    masks: List[np.ndarray] = []
    for idx in range(edges.size - 1):
        left = edges[idx]
        right = edges[idx + 1]
        if idx == edges.size - 2:
            mask = (x_vals >= left) & (x_vals <= right)
        else:
            mask = (x_vals >= left) & (x_vals < right)
        masks.append(mask)
    return masks


def apply_particle_motion_observation(
    xs: np.ndarray,
    ys: np.ndarray,
    t: float,
    comps_proc: Sequence[Tuple[float, float, float, float, float]],
    orbit_scale: float,
    drift_scale: float,
) -> Tuple[np.ndarray, np.ndarray]:
    if xs.size == 0 or ys.size == 0 or not comps_proc:
        return xs, ys
    x_disp = np.zeros_like(xs, dtype=np.float32)
    y_disp = np.zeros_like(ys, dtype=np.float32)
    for amp, k, omega, theta, phase0 in comps_proc:
        phase = k * (np.cos(theta) * xs + np.sin(theta) * ys) - omega * t + phase0
        horiz = float(orbit_scale) * float(amp) * np.cos(phase, dtype=np.float32)
        x_disp += horiz * np.cos(theta, dtype=np.float32)
        y_disp += horiz * np.sin(theta, dtype=np.float32)
        drift = float(drift_scale) * float(amp) * float(amp) * max(0.0, t) / max(1e-6, omega)
        x_disp += np.float32(drift * np.cos(theta))
        y_disp += np.float32(drift * np.sin(theta))
    return (xs + x_disp).astype(np.float32), (ys + y_disp).astype(np.float32)


def estimate_foam_mask(pts: np.ndarray, t: float, field_scale_xy: Tuple[float, float], z_quantile: float) -> np.ndarray:
    if pts.size == 0:
        return np.zeros(0, dtype=bool)
    xs = pts[:, 0]
    ys = pts[:, 1]
    zs = pts[:, 2]
    q = min(0.99, max(0.70, float(z_quantile)))
    z_thr = float(np.quantile(zs, q)) if zs.size > 0 else float("inf")
    sx = max(1.0, float(field_scale_xy[0]))
    sy = max(1.0, float(field_scale_xy[1]))
    burst = 0.5 + 0.5 * np.sin(xs / sx - 0.35 * float(t)) * np.cos(ys / sy + 0.21 * float(t))
    return (zs >= z_thr) & (burst > 0.55)


def apply_nonstationary_surface_burst(
    pts: np.ndarray,
    t: float,
    field_scale_xy: Tuple[float, float],
    burst_gain: float,
    roughness_sigma_m: float,
    rng_obs: np.random.Generator,
) -> Tuple[np.ndarray, np.ndarray]:
    if pts.size == 0:
        return pts, np.zeros(0, dtype=bool)
    gain = max(0.0, float(burst_gain))
    rough = max(0.0, float(roughness_sigma_m))
    if gain <= 1e-9 and rough <= 1e-9:
        return pts, np.zeros(pts.shape[0], dtype=bool)
    xs = pts[:, 0]
    ys = pts[:, 1]
    sx = max(1.0, float(field_scale_xy[0]))
    sy = max(1.0, float(field_scale_xy[1]))
    burst_field = 0.5 + 0.5 * np.sin(xs / sx + 0.43 * float(t)) * np.sin(ys / sy - 0.31 * float(t))
    burst_mask = burst_field > 0.82
    pts_out = pts.copy()
    if gain > 1e-9:
        pts_out[:, 2] = pts_out[:, 2] * (1.0 + gain * np.maximum(0.0, burst_field - 0.82) / max(1e-6, 1.0 - 0.82))
    if rough > 1e-9 and np.any(burst_mask):
        pts_out[burst_mask, 2] += rng_obs.normal(0.0, rough, int(np.count_nonzero(burst_mask))).astype(np.float32)
    return pts_out.astype(np.float32), burst_mask


def apply_reflectivity_observation(
    pts: np.ndarray,
    t: float,
    comps_proc: Sequence[Tuple[float, float, float, float, float]],
    rng_obs: np.random.Generator,
    field_scale_xy: Tuple[float, float],
    keep_ratio_min: float,
    keep_ratio_max: float,
    frame_dropout_prob: float,
    frame_dropout_scale_min: float,
    frame_dropout_scale_max: float,
    range_decay_ref_m: float,
    slope_drop_scale: float,
    foam_mask: np.ndarray,
) -> np.ndarray:
    if pts.size == 0:
        return pts
    xs = pts[:, 0]
    ys = pts[:, 1]
    zs = pts[:, 2]
    sx = max(1.0, float(field_scale_xy[0]))
    sy = max(1.0, float(field_scale_xy[1]))
    field = 0.5 + 0.25 * np.sin((xs - 0.12 * float(t)) / sx) + 0.25 * np.cos((ys + 0.07 * float(t)) / sy)
    field = np.clip(field, 0.0, 1.0)
    keep_min = min(1.0, max(0.0, float(keep_ratio_min)))
    keep_max = min(1.0, max(keep_min, float(keep_ratio_max)))
    keep_prob = keep_min + (keep_max - keep_min) * field
    range_ref = max(1.0, float(range_decay_ref_m))
    ranges = np.sqrt(xs * xs + ys * ys + zs * zs)
    range_gain = 1.0 / (1.0 + ranges / range_ref)
    range_gain = np.clip(1.35 * range_gain, 0.25, 1.0)
    keep_prob *= range_gain
    if comps_proc:
        dzdx = np.zeros_like(xs, dtype=np.float32)
        dzdy = np.zeros_like(ys, dtype=np.float32)
        for amp, k, omega, theta, phase0 in comps_proc:
            phase = k * (np.cos(theta) * xs + np.sin(theta) * ys) - omega * t + phase0
            cos_phase = np.cos(phase).astype(np.float32)
            dzdx += np.float32(amp * k * np.cos(theta)) * cos_phase
            dzdy += np.float32(amp * k * np.sin(theta)) * cos_phase
        slope_mag = np.sqrt(dzdx * dzdx + dzdy * dzdy)
        slope_scale = max(1e-6, float(slope_drop_scale))
        slope_gain = np.exp(-np.maximum(0.0, slope_mag) / slope_scale)
        slope_gain = np.clip(slope_gain, 0.15, 1.0)
        keep_prob *= slope_gain
    if foam_mask is not None and foam_mask.shape[0] == keep_prob.shape[0]:
        keep_prob = np.where(foam_mask, np.minimum(1.0, keep_prob * 1.35 + 0.10), keep_prob)
    if float(frame_dropout_prob) > 1e-6 and float(rng_obs.random()) < float(frame_dropout_prob):
        dropout_scale = float(rng_obs.uniform(min(frame_dropout_scale_min, frame_dropout_scale_max), max(frame_dropout_scale_min, frame_dropout_scale_max)))
        keep_prob *= max(0.0, dropout_scale)
    mask = rng_obs.random(pts.shape[0]) < keep_prob
    if not np.any(mask) and pts.shape[0] > 0:
        mask[int(rng_obs.integers(0, pts.shape[0]))] = True
    return pts[mask].astype(np.float32)


def apply_observation_effects(
    pts: np.ndarray,
    t: float,
    comps_proc: Sequence[Tuple[float, float, float, float, float]],
    rng_obs: np.random.Generator,
    obs: Dict[str, float],
) -> np.ndarray:
    pts_obs = pts.astype(np.float32, copy=True)
    burst_mask = np.zeros(pts_obs.shape[0], dtype=bool)
    if obs["nonstationary_enable"]:
        pts_obs, burst_mask = apply_nonstationary_surface_burst(
            pts_obs,
            t,
            (obs["nonstationary_field_scale_x"], obs["nonstationary_field_scale_y"]),
            obs["nonstationary_burst_gain"],
            obs["nonstationary_roughness_sigma_m"],
            rng_obs,
        )
    foam_mask = np.zeros(pts_obs.shape[0], dtype=bool)
    if obs["foam_enable"]:
        foam_mask = estimate_foam_mask(pts_obs, t, (obs["foam_field_scale_x"], obs["foam_field_scale_y"]), obs["foam_z_quantile"])
    if abs(obs["ship_speed_mps"]) > 1e-9 and pts_obs.shape[0] > 0:
        x_min = float(np.min(pts_obs[:, 0]))
        x_span = max(1e-6, obs["domain_length_x"])
        ship_shift = math.fmod(obs["ship_speed_mps"] * float(t), x_span)
        pts_obs[:, 0] = x_min + np.mod(pts_obs[:, 0] - x_min - np.float32(ship_shift), x_span)
    pts_obs = apply_reflectivity_observation(
        pts_obs,
        t,
        comps_proc,
        rng_obs,
        (obs["reflectivity_field_scale_x"], obs["reflectivity_field_scale_y"]),
        obs["keep_ratio_min"],
        obs["keep_ratio_max"],
        obs["frame_dropout_prob"],
        obs["frame_dropout_scale_min"],
        obs["frame_dropout_scale_max"],
        obs["range_decay_ref_m"],
        obs["slope_drop_scale"],
        foam_mask,
    )
    return pts_obs.astype(np.float32)


def build_components() -> List[Tuple[float, float, float, float, float]]:
    components = [
        (0.28, 156.0, 10.0, -28.0, 0.0),
        (0.24, 125.0, 9.0, -35.0, 0.0),
        (0.22, 196.0, 11.2, -20.0, 0.0),
        (0.18, 225.0, 12.0, -40.0, 0.0),
        (0.16, 100.0, 8.0, -15.0, 0.0),
        (0.14, 64.0, 6.4, -5.0, 0.0),
    ]
    comps_proc = []
    for amp, wl, period, direction_deg, phase0 in components:
        k = 2.0 * math.pi / wl
        omega = 2.0 * math.pi / period
        theta = math.radians(direction_deg)
        comps_proc.append((amp, k, omega, theta, phase0))
    return comps_proc


def build_points(
    t: float,
    xs0: np.ndarray,
    ys0: np.ndarray,
    comps_proc: Sequence[Tuple[float, float, float, float, float]],
) -> np.ndarray:
    xs_eff, ys_eff = apply_particle_motion_observation(xs0, ys0, t, comps_proc, 0.35, 0.04)
    z = np.zeros_like(xs_eff, dtype=np.float32)
    for amp, k, omega, theta, phase0 in comps_proc:
        z += (amp * np.sin(k * (np.cos(theta) * xs_eff + np.sin(theta) * ys_eff) - omega * t + phase0)).astype(np.float32)
    return np.column_stack((xs_eff, ys_eff, z)).astype(np.float32)


def compute_expected_weights(xs0: np.ndarray, x_min: float, x_max: float, n_bands: int) -> np.ndarray:
    masks = split_fixed_x_bands(xs0, n_bands, x_min, x_max)
    counts = np.asarray([float(np.count_nonzero(mask)) for mask in masks], dtype=float)
    if float(np.sum(counts)) <= 1e-9:
        return np.full(max(1, int(n_bands)), 1.0 / float(max(1, int(n_bands))), dtype=float)
    return counts / float(np.sum(counts))


def scan_scenario(
    run_sec: int,
    xs0: np.ndarray,
    ys0: np.ndarray,
    comps_proc: Sequence[Tuple[float, float, float, float, float]],
    x_min: float,
    x_max: float,
    n_bands: int,
    obs: Dict[str, float],
) -> Tuple[np.ndarray, np.ndarray]:
    expected_weights = compute_expected_weights(xs0, x_min, x_max, n_bands)
    rows = []
    for t in range(run_sec + 1):
        pts = build_points(float(t), xs0, ys0, comps_proc)
        pts_obs = apply_observation_effects(pts, float(t), comps_proc, np.random.default_rng(1000 + t), obs)
        x_vals = pts_obs[:, 0] if pts_obs.size > 0 else np.array([], dtype=np.float32)
        masks = split_fixed_x_bands(x_vals, n_bands, x_min, x_max) if x_vals.size > 0 else [np.zeros(0, dtype=bool) for _ in range(n_bands)]
        counts = np.asarray([float(np.count_nonzero(mask)) for mask in masks], dtype=float)
        total = float(np.sum(counts))
        if total <= 1e-9:
            coverage = np.full(n_bands, np.nan, dtype=float)
        else:
            expected_counts = total * expected_weights
            coverage = np.asarray([
                (counts[idx] / expected_counts[idx]) if expected_counts[idx] > 1e-9 else np.nan
                for idx in range(n_bands)
            ], dtype=float)
        rows.append(np.concatenate(([float(t), total], counts, coverage)))
    return expected_weights, np.asarray(rows, dtype=float)


def save_csv(path: Path, scenario_rows: Dict[str, np.ndarray], expected_weights_map: Dict[str, np.ndarray], n_bands: int) -> None:
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        header = ["scenario", "t_sec", "total_count"]
        for idx in range(n_bands):
            header.append(f"count_band{idx}")
        for idx in range(n_bands):
            header.append(f"coverage_ratio_band{idx}")
        for idx in range(n_bands):
            header.append(f"expected_weight_band{idx}")
        writer.writerow(header)
        for label, rows in scenario_rows.items():
            expected_weights = expected_weights_map[label]
            for row in rows:
                writer.writerow([label] + [f"{float(v):.6f}" for v in row] + [f"{float(v):.6f}" for v in expected_weights])


def save_plot(path: Path, scenario_rows: Dict[str, np.ndarray], expected_weights_map: Dict[str, np.ndarray], n_bands: int) -> None:
    fig, axes = plt.subplots(len(scenario_rows), 1, figsize=(14, 3.4 * len(scenario_rows)), dpi=150, sharex=True)
    if len(scenario_rows) == 1:
        axes = [axes]
    for ax, (label, rows) in zip(axes, scenario_rows.items()):
        t = rows[:, 0]
        for idx in range(n_bands):
            coverage = rows[:, 2 + n_bands + idx]
            ax.plot(t, coverage, label=f"band{idx}", linewidth=1.2)
        ax.axhline(1.0, color="black", linewidth=0.8, linestyle="--")
        weights_text = ", ".join(f"b{idx}={expected_weights_map[label][idx]:.3f}" for idx in range(n_bands))
        ax.set_title(f"{label} | expected weights: {weights_text}")
        ax.set_ylabel("coverage_ratio")
        ax.grid(True, alpha=0.25)
        ax.legend(loc="upper right", ncol=n_bands)
    axes[-1].set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="扫描生成端 range decay 与采样中心解耦后的固定带 coverage_ratio 基线。")
    parser.add_argument("--run-sec", type=int, default=1200)
    parser.add_argument("--output-dir", default="/home/ouc/catkin_ws/wave_eval/generator_coverage_scan")
    parser.add_argument("--n-bands", type=int, default=3)
    parser.add_argument("--x-min", type=float, default=10.0)
    parser.add_argument("--x-max", type=float, default=150.0)
    parser.add_argument("--n-points", type=int, default=320)
    args = parser.parse_args()

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    comps_proc = build_components()
    base_obs = {
        "domain_length_x": 120.0,
        "reflectivity_field_scale_x": 18.0,
        "reflectivity_field_scale_y": 8.0,
        "keep_ratio_min": 0.08,
        "keep_ratio_max": 1.0,
        "frame_dropout_prob": 0.20,
        "frame_dropout_scale_min": 0.20,
        "frame_dropout_scale_max": 0.60,
        "range_decay_ref_m": 55.0,
        "slope_drop_scale": 0.70,
        "ship_speed_mps": 1.2,
        "foam_enable": True,
        "foam_field_scale_x": 12.0,
        "foam_field_scale_y": 5.0,
        "foam_z_quantile": 0.88,
        "nonstationary_enable": True,
        "nonstationary_field_scale_x": 20.0,
        "nonstationary_field_scale_y": 7.0,
        "nonstationary_burst_gain": 0.12,
        "nonstationary_roughness_sigma_m": 0.02,
    }
    scenarios = [
        ("center60_norange", (60.0, 0.0), 1.0e9),
        ("center60_range55", (60.0, 0.0), 55.0),
        ("center72_norange", (72.0, 0.0), 1.0e9),
        ("center72_range55", (72.0, 0.0), 55.0),
    ]
    scenario_rows: Dict[str, np.ndarray] = {}
    expected_weights_map: Dict[str, np.ndarray] = {}
    for label, center, range_decay_ref_m in scenarios:
        xs0, ys0 = sample_gaussian_points(42, args.n_points, 120.0, 40.0, center, (18.0, 8.0))
        obs = dict(base_obs)
        obs["range_decay_ref_m"] = float(range_decay_ref_m)
        expected_weights, rows = scan_scenario(
            args.run_sec,
            xs0,
            ys0,
            comps_proc,
            args.x_min,
            args.x_max,
            args.n_bands,
            obs,
        )
        scenario_rows[label] = rows
        expected_weights_map[label] = expected_weights

    for label, weights in expected_weights_map.items():
        weights_text = ",".join(f"{float(v):.6f}" for v in weights)
        print(f"{label}: expected_band_weights=[{weights_text}]")

    csv_path = output_dir / "coverage_scan.csv"
    plot_path = output_dir / "coverage_scan.png"
    save_csv(csv_path, scenario_rows, expected_weights_map, args.n_bands)
    save_plot(plot_path, scenario_rows, expected_weights_map, args.n_bands)
    print(f"csv: {csv_path}")
    print(f"plot: {plot_path}")


if __name__ == "__main__":
    main()
