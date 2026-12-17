#!/usr/bin/env python3
import math
from typing import Any, List, Tuple

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Float32MultiArray, MultiArrayDimension, String


def make_fields() -> List[PointField]:
    return [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]


def parse_components(raw_list) -> List[Tuple[float, float, float, float, float]]:
    comps: List[Tuple[float, float, float, float, float]] = []
    for item in raw_list:
        if not isinstance(item, (list, tuple)):
            continue
        if len(item) < 3:
            continue
        amp = float(item[0])
        wl = float(item[1])
        period = float(item[2])
        direction_deg = float(item[3]) if len(item) >= 4 else 0.0
        phase0 = float(item[4]) if len(item) >= 5 else 0.0
        comps.append((amp, wl, period, direction_deg, phase0))
    return comps


def _param_str(name: str, default: str) -> str:
    raw = rospy.get_param(name, default)
    return str(raw)


def _to_float(raw: Any, default: float) -> float:
    try:
        return float(raw)
    except Exception:
        return float(default)


def _to_int(raw: Any, default: int) -> int:
    try:
        return int(raw)
    except Exception:
        return int(default)


def _param_bool(name: str, default: bool) -> bool:
    raw = rospy.get_param(name, default)
    if isinstance(raw, bool):
        return raw
    if isinstance(raw, str):
        return raw.strip().lower() in ("1", "true", "yes", "on")
    return bool(raw)


def _param_float(name: str, default: float) -> float:
    raw = rospy.get_param(name, default)
    return _to_float(raw, default)


def _param_int(name: str, default: int) -> int:
    raw = rospy.get_param(name, default)
    return _to_int(raw, default)


def _param_pair_float(name: str, default: Tuple[float, float]) -> Tuple[float, float]:
    raw = rospy.get_param(name, list(default))
    if isinstance(raw, (list, tuple)) and len(raw) >= 2:
        return _to_float(raw[0], default[0]), _to_float(raw[1], default[1])
    return float(default[0]), float(default[1])


def _param_triple_float(name: str, default: Tuple[float, float, float]) -> Tuple[float, float, float]:
    raw = rospy.get_param(name, list(default))
    if isinstance(raw, (list, tuple)) and len(raw) >= 3:
        return (
            _to_float(raw[0], default[0]),
            _to_float(raw[1], default[1]),
            _to_float(raw[2], default[2]),
        )
    return float(default[0]), float(default[1]), float(default[2])


def _rpy_deg_to_quaternion(roll_deg: float, pitch_deg: float, yaw_deg: float) -> Tuple[float, float, float, float]:
    roll = math.radians(float(roll_deg))
    pitch = math.radians(float(pitch_deg))
    yaw = math.radians(float(yaw_deg))
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return float(qx), float(qy), float(qz), float(qw)


def _apply_particle_motion_observation(
    xs: np.ndarray,
    ys: np.ndarray,
    t: float,
    comps_proc: List[Tuple[float, float, float, float, float]],
    orbit_scale: float,
    drift_scale: float,
) -> Tuple[np.ndarray, np.ndarray]:
    """给理想采样点叠加非闭合质点运动近似。"""
    if xs.size == 0 or ys.size == 0 or not comps_proc:
        return xs, ys
    x_disp = np.zeros_like(xs, dtype=np.float32)
    y_disp = np.zeros_like(ys, dtype=np.float32)
    for amp, k, omega, theta, phase0 in comps_proc:
        phase = k * (np.cos(theta) * xs + np.sin(theta) * ys) - omega * t + phase0
        phase = phase.astype(np.float32)
        horiz = float(orbit_scale) * float(amp) * np.cos(phase, dtype=np.float32)
        x_disp += horiz * np.cos(theta, dtype=np.float32)
        y_disp += horiz * np.sin(theta, dtype=np.float32)
        drift = float(drift_scale) * float(amp) * float(amp) * max(0.0, t) / max(1e-6, omega)
        x_disp += np.float32(drift * np.cos(theta))
        y_disp += np.float32(drift * np.sin(theta))
    return (xs + x_disp).astype(np.float32), (ys + y_disp).astype(np.float32)


def _apply_reflectivity_observation(
    pts: np.ndarray,
    t: float,
    comps_proc: List[Tuple[float, float, float, float, float]],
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
    """按空间反射率场和整帧弱回波概率做缺测/稀疏化。"""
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
    if float(frame_dropout_prob) > 1e-6:
        if float(rng_obs.random()) < float(frame_dropout_prob):
            dropout_scale_min = min(float(frame_dropout_scale_min), float(frame_dropout_scale_max))
            dropout_scale_max = max(float(frame_dropout_scale_min), float(frame_dropout_scale_max))
            dropout_scale_min = max(0.0, dropout_scale_min)
            dropout_scale_max = max(dropout_scale_min, dropout_scale_max)
            keep_prob *= float(rng_obs.uniform(dropout_scale_min, dropout_scale_max))
    mask = rng_obs.random(pts.shape[0]) < keep_prob
    if not np.any(mask) and pts.shape[0] > 0:
        mask[int(rng_obs.integers(0, pts.shape[0]))] = True
    return pts[mask].astype(np.float32)


def _estimate_foam_mask(
    pts: np.ndarray,
    t: float,
    field_scale_xy: Tuple[float, float],
    z_quantile: float,
) -> np.ndarray:
    """估计白沫/碎浪高反射区域。"""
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


def _apply_surface_thickness(
    pts: np.ndarray,
    rng_obs: np.random.Generator,
    base_sigma_m: float,
    foam_sigma_m: float,
    foam_mask: np.ndarray,
    burst_mask: np.ndarray,
) -> np.ndarray:
    """给海面点云增加厚层与毛糙感。"""
    if pts.size == 0:
        return pts
    base_sigma = max(0.0, float(base_sigma_m))
    foam_sigma = max(base_sigma, float(foam_sigma_m))
    if base_sigma <= 1e-9 and foam_sigma <= 1e-9:
        return pts
    sigma = np.full(pts.shape[0], base_sigma, dtype=np.float32)
    if foam_mask is not None and foam_mask.shape[0] == sigma.shape[0]:
        sigma = np.where(foam_mask, foam_sigma, sigma)
    if burst_mask is not None and burst_mask.shape[0] == sigma.shape[0]:
        sigma = np.where(burst_mask, np.maximum(sigma, np.float32(base_sigma * 1.8)), sigma)
    z_jitter = rng_obs.normal(0.0, 1.0, pts.shape[0]).astype(np.float32) * sigma
    pts_out = pts.copy()
    pts_out[:, 2] += z_jitter
    return pts_out.astype(np.float32)


def _apply_nonstationary_surface_burst(
    pts: np.ndarray,
    t: float,
    field_scale_xy: Tuple[float, float],
    burst_gain: float,
    roughness_sigma_m: float,
    rng_obs: np.random.Generator,
) -> Tuple[np.ndarray, np.ndarray]:
    """叠加局部短时增强、变乱、变碎的非平稳观测效应。"""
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


def _append_air_noise_points(
    pts: np.ndarray,
    rng_obs: np.random.Generator,
    noise_ratio: float,
    noise_count: int,
    z_range: Tuple[float, float],
    foam_mask: np.ndarray,
    cluster_spread_xy: Tuple[float, float],
    forward_bias: float,
    crest_offset_z: Tuple[float, float],
) -> np.ndarray:
    """在海面点云上叠加空中离群噪点。"""
    if pts.size == 0:
        return pts
    ratio = max(0.0, float(noise_ratio))
    count = max(0, int(noise_count))
    n_noise = max(count, int(round(pts.shape[0] * ratio)))
    if n_noise <= 0:
        return pts
    anchors = pts
    if foam_mask is not None and foam_mask.shape[0] == pts.shape[0] and np.any(foam_mask):
        anchors = pts[foam_mask]
    if anchors.shape[0] == 0:
        anchors = pts
    x_vals = anchors[:, 0].astype(np.float32)
    x_min = float(np.min(x_vals))
    x_max = float(np.max(x_vals))
    x_span = max(1e-6, x_max - x_min)
    weights = ((x_vals - x_min) / x_span) ** max(0.0, float(forward_bias))
    weights = np.where(np.isfinite(weights), weights, 0.0)
    if float(np.sum(weights)) <= 1e-9:
        weights = None
    else:
        weights = weights / float(np.sum(weights))
    idx = rng_obs.choice(anchors.shape[0], size=n_noise, replace=True, p=weights)
    centers = anchors[idx]
    sx = max(1e-3, float(cluster_spread_xy[0]))
    sy = max(1e-3, float(cluster_spread_xy[1]))
    z0 = min(float(crest_offset_z[0]), float(crest_offset_z[1]))
    z1 = max(float(crest_offset_z[0]), float(crest_offset_z[1]))
    z_min = min(float(z_range[0]), float(z_range[1]))
    z_max = max(float(z_range[0]), float(z_range[1]))
    noise = np.empty((n_noise, 3), dtype=np.float32)
    noise[:, 0] = centers[:, 0] + rng_obs.normal(0.0, sx, n_noise).astype(np.float32)
    noise[:, 1] = centers[:, 1] + rng_obs.normal(0.0, sy, n_noise).astype(np.float32)
    crest_lift = rng_obs.uniform(z0, z1, n_noise).astype(np.float32)
    noise[:, 2] = centers[:, 2] + crest_lift
    noise[:, 2] = np.clip(noise[:, 2], z_min, z_max)
    return np.vstack((pts, noise)).astype(np.float32)


def _apply_observation_effects(
    pts: np.ndarray,
    t: float,
    comps_proc: List[Tuple[float, float, float, float, float]],
    rng_obs: np.random.Generator,
    domain_length_x: float,
    obs_reflectivity_enable: bool,
    obs_reflectivity_field_scale_xy: Tuple[float, float],
    obs_keep_ratio_min: float,
    obs_keep_ratio_max: float,
    obs_frame_dropout_prob: float,
    obs_frame_dropout_scale_min: float,
    obs_frame_dropout_scale_max: float,
    obs_range_decay_ref_m: float,
    obs_slope_drop_scale: float,
    obs_ship_speed_mps: float,
    obs_foam_enable: bool,
    obs_foam_field_scale_xy: Tuple[float, float],
    obs_foam_z_quantile: float,
    obs_surface_thickness_enable: bool,
    obs_surface_thickness_sigma_m: float,
    obs_surface_thickness_foam_sigma_m: float,
    obs_nonstationary_enable: bool,
    obs_nonstationary_field_scale_xy: Tuple[float, float],
    obs_nonstationary_burst_gain: float,
    obs_nonstationary_roughness_sigma_m: float,
    obs_air_noise_enable: bool,
    obs_air_noise_ratio: float,
    obs_air_noise_count: int,
    obs_air_noise_z_range: Tuple[float, float],
    obs_air_noise_cluster_spread_xy: Tuple[float, float],
    obs_air_noise_forward_bias: float,
    obs_air_noise_crest_offset_z: Tuple[float, float],
) -> np.ndarray:
    """把观测层效应叠加到理想海面点云。"""
    pts_obs = pts.astype(np.float32, copy=True)
    if pts_obs.size == 0:
        return pts_obs
    burst_mask = np.zeros(pts_obs.shape[0], dtype=bool)
    if obs_nonstationary_enable:
        pts_obs, burst_mask = _apply_nonstationary_surface_burst(
            pts_obs,
            t,
            obs_nonstationary_field_scale_xy,
            obs_nonstationary_burst_gain,
            obs_nonstationary_roughness_sigma_m,
            rng_obs,
        )
    foam_mask = np.zeros(pts_obs.shape[0], dtype=bool)
    if obs_foam_enable:
        foam_mask = _estimate_foam_mask(
            pts_obs,
            t,
            obs_foam_field_scale_xy,
            obs_foam_z_quantile,
        )
    if abs(float(obs_ship_speed_mps)) > 1e-9:
        x_min = float(np.min(pts_obs[:, 0])) if pts_obs.shape[0] > 0 else 0.0
        x_span = max(1e-6, float(domain_length_x))
        ship_shift = math.fmod(float(obs_ship_speed_mps) * float(t), x_span)
        pts_obs[:, 0] = x_min + np.mod(pts_obs[:, 0] - x_min - np.float32(ship_shift), x_span)
    if obs_reflectivity_enable:
        pts_obs = _apply_reflectivity_observation(
            pts_obs,
            t,
            comps_proc,
            rng_obs,
            obs_reflectivity_field_scale_xy,
            obs_keep_ratio_min,
            obs_keep_ratio_max,
            obs_frame_dropout_prob,
            obs_frame_dropout_scale_min,
            obs_frame_dropout_scale_max,
            obs_range_decay_ref_m,
            obs_slope_drop_scale,
            foam_mask,
        )
        if foam_mask.shape[0] != pts_obs.shape[0]:
            foam_mask = _estimate_foam_mask(
                pts_obs,
                t,
                obs_foam_field_scale_xy,
                obs_foam_z_quantile,
            ) if obs_foam_enable else np.zeros(pts_obs.shape[0], dtype=bool)
        if burst_mask.shape[0] != pts_obs.shape[0]:
            burst_mask = np.zeros(pts_obs.shape[0], dtype=bool)
    if obs_surface_thickness_enable:
        pts_obs = _apply_surface_thickness(
            pts_obs,
            rng_obs,
            obs_surface_thickness_sigma_m,
            obs_surface_thickness_foam_sigma_m,
            foam_mask,
            burst_mask,
        )
    if obs_air_noise_enable:
        pts_obs = _append_air_noise_points(
            pts_obs,
            rng_obs,
            obs_air_noise_ratio,
            obs_air_noise_count,
            obs_air_noise_z_range,
            foam_mask,
            obs_air_noise_cluster_spread_xy,
            obs_air_noise_forward_bias,
            obs_air_noise_crest_offset_z,
        )
    return pts_obs.astype(np.float32)


def _angle_diff_deg(curr: np.ndarray, ref: np.ndarray) -> np.ndarray:
    diff = np.array(curr, dtype=np.float32) - np.array(ref, dtype=np.float32)
    return ((diff + 180.0) % 360.0 - 180.0).astype(np.float32)


def compute_time_domain_h13(
    components: List[Tuple[float, float, float, float, float]],
    window_sec: float,
    dt: float,
) -> float:
    comps = []
    max_period = 0.0
    for amp, _, period, _, phase0 in components:
        period = float(period)
        if period <= 1e-9:
            continue
        omega = 2.0 * math.pi / period
        comps.append((float(amp), omega, float(phase0)))
        max_period = max(max_period, period)

    if not comps:
        return float("nan")

    t_span = max(30.0, float(window_sec), 8.0 * max_period)
    dt = max(0.01, float(dt))
    n_samples = int(t_span / dt) + 1
    max_samples = 200000
    if n_samples > max_samples:
        dt = t_span / float(max_samples)
        n_samples = max_samples

    t = np.linspace(0.0, t_span, n_samples, endpoint=False, dtype=float)
    eta = np.zeros_like(t, dtype=float)
    for amp, omega, phase0 in comps:
        eta += amp * np.sin(-omega * t + phase0)

    cross = np.where((eta[:-1] < 0.0) & (eta[1:] >= 0.0))[0]
    if cross.size < 2:
        span = float(np.max(eta) - np.min(eta))
        return span if span > 0.0 else float("nan")

    wave_heights: List[float] = []
    for i in range(int(cross.size) - 1):
        start = int(cross[i]) + 1
        end = int(cross[i + 1]) + 1
        if end - start < 2:
            continue
        seg = eta[start : end + 1]
        h = float(np.max(seg) - np.min(seg))
        if np.isfinite(h) and h > 0.0:
            wave_heights.append(h)

    if not wave_heights:
        span = float(np.max(eta) - np.min(eta))
        return span if span > 0.0 else float("nan")

    hs_sorted = np.sort(np.asarray(wave_heights, dtype=float))[::-1]
    n_top = max(1, int(np.ceil(hs_sorted.size / 3.0)))
    return float(np.mean(hs_sorted[:n_top]))


def main() -> None:
    rospy.init_node("wave_irregular_publisher")

    # 发布设置：话题、坐标系、频率
    topic = _param_str("~topic", "/livox/lidar")
    frame_id = _param_str("~frame_id", "livox_frame")
    rate_hz = _param_float("~rate", 10.0)

    # 空间范围与采样方式（规则网格或随机均匀采样）
    length_x = _param_float("~length_x", 80.0)
    width_y = _param_float("~width_y", 30.0)
    # x 起点偏移：采样域为 [x_offset, x_offset+length_x]。
    # 历史实现把 x 固定在 [0, length_x]，而 R5.9 生成端与 portable 版都用
    # x_offset=-S/2 使小域居中于原点。若此处仍从 0 开始，6×6 m 域的 bbox 中心
    # 会落在 (3,0)，重建端自动 3×3 探针网格随之偏心 ⇒ ZC H1/3 与 probe 测向
    # 同时跑偏，而 4σ/集合谱/LSE（不依赖探针几何）仍然正常。
    x_offset = _param_float("~x_offset", 0.0)
    dx = _param_float("~dx", 0.25)
    dy = _param_float("~dy", 0.25)
    random_sampling = _param_bool("~random_sampling", False)
    n_points = _param_int("~n_points", 20000)
    sample_seed = _param_int("~sample_seed", 42)
    sampling_mode = _param_str("~sampling_mode", "gaussian")
    # 高斯中心必须相对域起点定义：若固定写 length_x*0.6，把域平移到 [-3,3] 后
    # 中心仍落在 3.6（域外），截断会把点全部挤到右边界。
    gaussian_center = _param_pair_float(
        "~gaussian_center", (x_offset + length_x * 0.6, 0.0)
    )
    gaussian_std = _param_pair_float("~gaussian_std", (length_x * 0.15, width_y * 0.2))
    mixture_ratio = _param_float("~mixture_ratio", 0.7)
    gaussian_truncate = _param_bool("~gaussian_truncate", True)
    resample_each_frame = _param_bool("~resample_each_frame", False)
    rot_enable = _param_bool("~rot_enable", True)
    rot_topic = _param_str("~rot_topic", "/wave/rot_angles")
    # 姿态施加方向约定（决定 rot_enable 如何在点云上生效）：
    #   sensor：物理正确 —— 船体姿态 R_w 时，水平海面在传感器系里看见的是 R_wᵀ，
    #           故点云按 ``pts @ R_w`` 旋转；与同时发布的 IMU.orientation 自洽。
    #   legacy：历史行为 —— ``pts @ R_w.T``，方向与发布的姿态相反，
    #           与重建端的动态补偿模型不兼容（补偿会叠加两次）。
    rot_apply_sense = _param_str("~rot_apply_sense", "sensor").strip().lower()
    if rot_apply_sense not in ("sensor", "legacy"):
        print("[warn] rot_apply_sense=%s 非法，回退为 sensor" % rot_apply_sense)
        rot_apply_sense = "sensor"
    rot_max_deg = _param_triple_float("~rot_max_deg", (5.0, 5.0, 0.0))
    rot_seed = _param_int("~rot_seed", 7)
    rot_each_frame = _param_bool("~rot_each_frame", True)
    rot_signal_mode = _param_str("~rot_signal_mode", "legacy").strip().lower()
    rot_sine_amp_deg = _param_triple_float("~rot_sine_amp_deg", (2.0, 2.0, 0.0))
    rot_sine_freq_hz = _param_triple_float("~rot_sine_freq_hz", (0.05, 0.07, 0.0))
    rot_walk_step_deg = _param_triple_float("~rot_walk_step_deg", (0.15, 0.15, 0.0))
    rot_zero_enable = _param_bool("~rot_zero_enable", False)
    rot_zero_init_samples = max(1, _param_int("~rot_zero_init_samples", 30))
    # 与重建端并行标定时，建议保持发布 IMU 为原始真实姿态，避免重复去零位。
    rot_publish_relative_imu = _param_bool("~rot_publish_relative_imu", False)
    fixed_transform_enable = _param_bool("~fixed_transform_enable", True)
    fixed_rot_y_deg = _param_float("~fixed_rot_y_deg", -15.0)
    fixed_z_offset_m = _param_float("~fixed_z_offset_m", -10.0)
    obs_enable = _param_bool("~obs_enable", False)
    obs_reflectivity_enable = _param_bool("~obs_reflectivity_enable", True)
    obs_reflectivity_field_scale_xy = _param_pair_float("~obs_reflectivity_field_scale_xy", (18.0, 8.0))
    obs_keep_ratio_min = _param_float("~obs_keep_ratio_min", 0.35)
    obs_keep_ratio_max = _param_float("~obs_keep_ratio_max", 1.00)
    obs_frame_dropout_prob = _param_float("~obs_frame_dropout_prob", 0.08)
    obs_frame_dropout_scale_min = _param_float("~obs_frame_dropout_scale_min", 0.15)
    obs_frame_dropout_scale_max = _param_float("~obs_frame_dropout_scale_max", 0.55)
    obs_range_decay_ref_m = _param_float("~obs_range_decay_ref_m", 45.0)
    obs_slope_drop_scale = _param_float("~obs_slope_drop_scale", 0.55)
    obs_ship_speed_mps = _param_float("~obs_ship_speed_mps", 0.0)
    obs_particle_motion_enable = _param_bool("~obs_particle_motion_enable", True)
    obs_particle_orbit_scale = _param_float("~obs_particle_orbit_scale", 0.35)
    obs_particle_drift_scale = _param_float("~obs_particle_drift_scale", 0.04)
    obs_foam_enable = _param_bool("~obs_foam_enable", True)
    obs_foam_field_scale_xy = _param_pair_float("~obs_foam_field_scale_xy", (12.0, 5.0))
    obs_foam_z_quantile = _param_float("~obs_foam_z_quantile", 0.88)
    obs_surface_thickness_enable = _param_bool("~obs_surface_thickness_enable", True)
    obs_surface_thickness_sigma_m = _param_float("~obs_surface_thickness_sigma_m", 0.03)
    obs_surface_thickness_foam_sigma_m = _param_float("~obs_surface_thickness_foam_sigma_m", 0.08)
    obs_nonstationary_enable = _param_bool("~obs_nonstationary_enable", True)
    obs_nonstationary_field_scale_xy = _param_pair_float("~obs_nonstationary_field_scale_xy", (20.0, 7.0))
    obs_nonstationary_burst_gain = _param_float("~obs_nonstationary_burst_gain", 0.18)
    obs_nonstationary_roughness_sigma_m = _param_float("~obs_nonstationary_roughness_sigma_m", 0.03)
    obs_air_noise_enable = _param_bool("~obs_air_noise_enable", True)
    obs_air_noise_ratio = _param_float("~obs_air_noise_ratio", 0.01)
    obs_air_noise_count = _param_int("~obs_air_noise_count", 0)
    obs_air_noise_z_range = _param_pair_float("~obs_air_noise_z_range", (0.5, 3.0))
    obs_air_noise_cluster_spread_xy = _param_pair_float("~obs_air_noise_cluster_spread_xy", (0.8, 0.5))
    obs_air_noise_forward_bias = _param_float("~obs_air_noise_forward_bias", 1.2)
    obs_air_noise_crest_offset_z = _param_pair_float("~obs_air_noise_crest_offset_z", (0.3, 1.2))
    params_topic = _param_str("~params_topic", "/wave/params_gen")
    summary_topic = _param_str("~summary_topic", "/wave/summary_gen")
    h13_topic = _param_str("~h13_topic", "/wave/summary_gen_h13")
    h13_window_sec = _param_float("~h13_window_sec", 600.0)
    h13_dt = _param_float("~h13_dt", 0.05)
    image_name_topic = _param_str("~image_name_topic", "/wave/image_name")
    image_name_rate_hz = _param_float("~image_name_rate", 10.0)

    # 波分量参数：振幅、波长、周期、方向（度）、初始相位
    raw_components = rospy.get_param(
        "~components",
        [
            # [0.10, 47, 5.5, -6],
            # [0.08, 39, 5.0, 8],
            # [0.07, 30, 4.4, 3],
            # [0.06, 58, 6.1, -12],
            # [0.05, 70, 6.7, 10],
            # [0.18, 100, 8.0, 18],
            # [0.15, 81, 7.2, 25],
            # [0.13, 125, 9.0, 12],
            # [0.11, 156, 10.0, 30],
            # [0.10, 64, 6.4, 5],
            # [0.09, 196, 11.2, 22],
            [0.28, 156, 10.0, -28],
            [0.24, 125, 9.0, -35],
            [0.22, 196, 11.2, -20],
            [0.18, 225, 12.0, -40],
            [0.16, 100, 8.0, -15],
            [0.14, 64, 6.4, -5],
        ],
    )
    components = parse_components(raw_components)
    if not components:
        rospy.logerr("No valid components provided; nothing to publish")
        return

    # 初始相位配置：可固定或随机
    phase_random = _param_bool("~phase_random", False)
    phase_seed = _param_int("~phase_seed", 1)
    rng = np.random.default_rng(phase_seed)
    comps_proc = []
    comps_pub = []
    # 将波长/周期转换为波数 k 与角频率 omega，同时确定传播方向和初始相位
    for amp, wl, period, direction_deg, phase0 in components:
        if phase_random:
            phase0 = float(rng.uniform(0.0, 2.0 * math.pi))
        k = 2.0 * math.pi / max(wl, 1e-9)
        omega = 2.0 * math.pi / max(period, 1e-9)
        theta = math.radians(direction_deg)
        comps_proc.append((amp, k, omega, theta, phase0))
        comps_pub.append((amp, wl, period, direction_deg, phase0))

    # 生成端统计量：有义波高、谱峰周期、浪向（能量加权平均方向）
    energies = [0.5 * float(amp) ** 2 for amp, _, _, _, _ in comps_pub]
    m0 = float(np.sum(energies)) if energies else 0.0
    hs_gen = 4.0 * math.sqrt(m0)
    hs_h13_gen = compute_time_domain_h13(comps_pub, h13_window_sec, h13_dt)
    if not np.isfinite(hs_h13_gen):
        hs_h13_gen = hs_gen
    if energies:
        idx_peak = int(np.argmax(np.array(energies, dtype=np.float32)))
        tp_gen = float(comps_pub[idx_peak][2])
        dirs_deg = [float(comp[3]) for comp in comps_pub]
        dirs_rad = np.deg2rad(np.array(dirs_deg, dtype=np.float32))
        w = np.array(energies, dtype=np.float32)
        c = float(np.sum(w * np.cos(dirs_rad)))
        s = float(np.sum(w * np.sin(dirs_rad)))
        dir_mean_gen = math.degrees(math.atan2(s, c)) if (c != 0.0 or s != 0.0) else 0.0
    else:
        tp_gen = 0.0
        dir_mean_gen = 0.0

    def _sample_uniform(rng: np.random.Generator, n: int) -> Tuple[np.ndarray, np.ndarray]:
        xs = rng.uniform(x_offset, x_offset + length_x, n).astype(np.float32)
        ys = rng.uniform(-width_y / 2.0, width_y / 2.0, n).astype(np.float32)
        return xs, ys

    def _sample_gaussian(rng: np.random.Generator, n: int) -> Tuple[np.ndarray, np.ndarray]:
        cx, cy = float(gaussian_center[0]), float(gaussian_center[1])
        sx, sy = float(gaussian_std[0]), float(gaussian_std[1])
        if sx <= 1e-6:
            sx = max(1e-6, 0.1 * length_x)
        if sy <= 1e-6:
            sy = max(1e-6, 0.1 * width_y)
        if not gaussian_truncate:
            xs = rng.normal(cx, sx, n).astype(np.float32)
            ys = rng.normal(cy, sy, n).astype(np.float32)
            xs = np.clip(xs, x_offset, x_offset + length_x)
            ys = np.clip(ys, -width_y / 2.0, width_y / 2.0)
            return xs, ys
        xs_list: List[np.ndarray] = []
        ys_list: List[np.ndarray] = []
        total = 0
        while total < n:
            m = max(32, int((n - total) * 1.6))
            xs = rng.normal(cx, sx, m).astype(np.float32)
            ys = rng.normal(cy, sy, m).astype(np.float32)
            mask = (
                (xs >= x_offset)
                & (xs <= x_offset + length_x)
                & (ys >= -width_y / 2.0)
                & (ys <= width_y / 2.0)
            )
            if np.any(mask):
                xs_list.append(xs[mask])
                ys_list.append(ys[mask])
                total = int(np.sum([arr.size for arr in xs_list]))
        xs_out = np.concatenate(xs_list)[:n]
        ys_out = np.concatenate(ys_list)[:n]
        return xs_out.astype(np.float32), ys_out.astype(np.float32)

    def _sample_points(rng: np.random.Generator, n: int) -> Tuple[np.ndarray, np.ndarray]:
        mode = sampling_mode.lower()
        if mode == "gaussian":
            return _sample_gaussian(rng, n)
        if mode == "mixture":
            ratio = min(1.0, max(0.0, mixture_ratio))
            n_g = int(round(n * ratio))
            n_u = n - n_g
            xs_g, ys_g = _sample_gaussian(rng, n_g) if n_g > 0 else (np.array([], dtype=np.float32), np.array([], dtype=np.float32))
            xs_u, ys_u = _sample_uniform(rng, n_u) if n_u > 0 else (np.array([], dtype=np.float32), np.array([], dtype=np.float32))
            xs = np.concatenate([xs_g, xs_u]) if n > 0 else np.array([], dtype=np.float32)
            ys = np.concatenate([ys_g, ys_u]) if n > 0 else np.array([], dtype=np.float32)
            if n > 1:
                idx = rng.permutation(n)
                xs = xs[idx]
                ys = ys[idx]
            return xs.astype(np.float32), ys.astype(np.float32)
        return _sample_uniform(rng, n)

    rng_sample = np.random.default_rng(sample_seed)
    if random_sampling:
        # 随机采样点：支持均匀/高斯/混合密度
        xs_flat, ys_flat = _sample_points(rng_sample, n_points)
    else:
        x_vals = np.arange(x_offset, x_offset + length_x + 1e-6, dx, dtype=np.float32)
        y_vals = np.arange(-width_y / 2.0, width_y / 2.0 + 1e-6, dy, dtype=np.float32)
        X, Y = np.meshgrid(x_vals, y_vals, indexing="ij")
    fields = make_fields()

    # 预先计算每个分量的空间投影，减少循环开销
    spatial_terms = []
    if not random_sampling:
        for _, k, _, theta, _ in comps_proc:
            spatial = k * (np.cos(theta) * X + np.sin(theta) * Y)
            spatial_terms.append(spatial)

    pub = rospy.Publisher(topic, PointCloud2, queue_size=1)
    pub_rot = rospy.Publisher(rot_topic, Imu, queue_size=1)
    pub_params = rospy.Publisher(params_topic, Float32MultiArray, queue_size=1)
    pub_summary = rospy.Publisher(summary_topic, Float32MultiArray, queue_size=1)
    pub_h13 = rospy.Publisher(h13_topic, Float32MultiArray, queue_size=1)
    pub_image_name = rospy.Publisher(image_name_topic, String, queue_size=10)
    rate = rospy.Rate(rate_hz)
    t0 = rospy.Time.now().to_sec()
    last_image_name_pub_sec = -1e9
    image_name_period = 1.0 / max(1e-6, image_name_rate_hz)
    rng_rot = np.random.default_rng(rot_seed)
    rng_obs = np.random.default_rng(sample_seed + 7919)
    rot_current = np.zeros(3, dtype=np.float32)
    rot_publish = np.zeros(3, dtype=np.float32)
    rot_raw = np.zeros(3, dtype=np.float32)
    rot_walk_state = np.zeros(3, dtype=np.float32)
    rot_sine_phase = rng_rot.uniform(0.0, 2.0 * math.pi, 3).astype(np.float32)
    rot_zero_ready = not rot_zero_enable
    rot_zero_count = 0
    rot_zero_accum = np.zeros(3, dtype=np.float64)
    rot_zero_deg = np.zeros(3, dtype=np.float32)

    def _sample_rotation() -> np.ndarray:
        rx_max, ry_max = float(rot_max_deg[0]), float(rot_max_deg[1])
        rx = float(rng_rot.uniform(-rx_max, rx_max))
        ry = float(rng_rot.uniform(-ry_max, ry_max))
        return np.array([rx, ry, 0.0], dtype=np.float32)

    def _compute_continuous_rotation(t_rel: float) -> np.ndarray:
        mode = rot_signal_mode
        if mode == "sine":
            amp = np.array(rot_sine_amp_deg, dtype=np.float32)
            freq = np.array(rot_sine_freq_hz, dtype=np.float32)
            phase = rot_sine_phase
            val = amp * np.sin(2.0 * math.pi * freq * float(t_rel) + phase)
            val[2] = 0.0
            return val.astype(np.float32)
        if mode == "random_walk":
            step = np.array(rot_walk_step_deg, dtype=np.float32)
            max_deg = np.array(rot_max_deg, dtype=np.float32)
            noise = rng_rot.normal(0.0, 1.0, 3).astype(np.float32) * step
            rot_walk_state[:] = rot_walk_state + noise
            rot_walk_state[:] = np.clip(rot_walk_state, -max_deg, max_deg)
            rot_walk_state[2] = 0.0
            return rot_walk_state.astype(np.float32)
        # legacy: 与旧逻辑兼容
        if rot_each_frame:
            return _sample_rotation()
        return rot_current

    def _apply_rotation(pts: np.ndarray, deg: np.ndarray) -> np.ndarray:
        if pts.size == 0:
            return pts
        rx, ry = np.deg2rad(deg[:2])
        rz = 0.0
        cx, sx = np.cos(rx), np.sin(rx)
        cy, sy = np.cos(ry), np.sin(ry)
        cz, sz = np.cos(rz), np.sin(rz)
        # Rz * Ry * Rx —— 这是"船体/传感器相对世界"的姿态矩阵 R_w
        R = np.array(
            [
                [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
                [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
                [-sy, cy * sx, cy * cx],
            ],
            dtype=np.float32,
        )
        if rot_apply_sense == "legacy":
            # 历史行为：pts @ R_wᵀ，与下面发布的 IMU 姿态方向相反
            return (pts @ R.T).astype(np.float32)
        # sensor：船体姿态 R_w 时传感器的观测为 p_lidar = R_wᵀ·p_level，
        # 行向量形式即 p_lidar_row = p_level_row @ R_w，与 IMU 发布自洽。
        return (pts @ R).astype(np.float32)

    def _apply_fixed_transform(pts: np.ndarray) -> np.ndarray:
        if pts.size == 0:
            return pts
        # 固定外参：绕 y 轴旋转 + z 轴平移
        ry = np.deg2rad(float(fixed_rot_y_deg))
        cy, sy = np.cos(ry), np.sin(ry)
        x = pts[:, 0]
        z = pts[:, 2]
        x_new = x * cy + z * sy
        z_new = -x * sy + z * cy + float(fixed_z_offset_m)
        pts_t = pts.copy()
        pts_t[:, 0] = x_new
        pts_t[:, 2] = z_new
        return pts_t.astype(np.float32)

    while not rospy.is_shutdown():
        t = rospy.Time.now().to_sec() - t0
        if rot_enable:
            rot_raw = _compute_continuous_rotation(t)
            rot_publish = rot_raw
            if rot_zero_enable:
                if not rot_zero_ready:
                    rot_zero_accum += rot_raw.astype(np.float64)
                    rot_zero_count += 1
                    if rot_zero_count >= rot_zero_init_samples:
                        rot_zero_deg = (rot_zero_accum / float(rot_zero_count)).astype(np.float32)
                        rot_zero_ready = True
                        rospy.loginfo(
                            "rot zero ready: samples=%d zero_rpy_deg=[%.3f, %.3f, %.3f]",
                            rot_zero_count,
                            float(rot_zero_deg[0]),
                            float(rot_zero_deg[1]),
                            float(rot_zero_deg[2]),
                        )
                    # 在零位预热阶段也输出真实姿态，便于源端与重建端并行标定。
                    rot_current = rot_raw
                else:
                    rot_current = _angle_diff_deg(rot_raw, rot_zero_deg)
                    if rot_publish_relative_imu:
                        rot_publish = rot_current
            else:
                rot_current = rot_raw
        else:
            rot_current = np.zeros(3, dtype=np.float32)
            rot_publish = np.zeros(3, dtype=np.float32)
        if random_sampling:
            if resample_each_frame:
                xs_flat, ys_flat = _sample_points(rng_sample, n_points)
            xs_eff = xs_flat
            ys_eff = ys_flat
            if obs_enable and obs_particle_motion_enable:
                xs_eff, ys_eff = _apply_particle_motion_observation(
                    xs_flat,
                    ys_flat,
                    t,
                    comps_proc,
                    obs_particle_orbit_scale,
                    obs_particle_drift_scale,
                )
            spatial_terms = []
            for _, k, _, theta, _ in comps_proc:
                spatial = k * (np.cos(theta) * xs_eff + np.sin(theta) * ys_eff)
                spatial_terms.append(spatial)
            z = np.zeros_like(xs_eff, dtype=np.float32)
            for (amp, _, omega, _, phase0), spatial in zip(comps_proc, spatial_terms):
                z += amp * np.sin(spatial - omega * t + phase0, dtype=np.float32)
            pts = np.column_stack((xs_eff, ys_eff, z))
        else:
            xs_grid = X.ravel().astype(np.float32)
            ys_grid = Y.ravel().astype(np.float32)
            xs_eff = xs_grid
            ys_eff = ys_grid
            if obs_enable and obs_particle_motion_enable:
                xs_eff, ys_eff = _apply_particle_motion_observation(
                    xs_grid,
                    ys_grid,
                    t,
                    comps_proc,
                    obs_particle_orbit_scale,
                    obs_particle_drift_scale,
                )
            z = np.zeros_like(xs_eff, dtype=np.float32)
            for amp, k, omega, theta, phase0 in comps_proc:
                spatial = k * (np.cos(theta) * xs_eff + np.sin(theta) * ys_eff)
                z += amp * np.sin(spatial - omega * t + phase0, dtype=np.float32)
            pts = np.column_stack((xs_eff, ys_eff, z))
        if obs_enable:
            pts = _apply_observation_effects(
                pts,
                t,
                comps_proc,
                rng_obs,
                length_x,
                obs_reflectivity_enable,
                obs_reflectivity_field_scale_xy,
                obs_keep_ratio_min,
                obs_keep_ratio_max,
                obs_frame_dropout_prob,
                obs_frame_dropout_scale_min,
                obs_frame_dropout_scale_max,
                obs_range_decay_ref_m,
                obs_slope_drop_scale,
                obs_ship_speed_mps,
                obs_foam_enable,
                obs_foam_field_scale_xy,
                obs_foam_z_quantile,
                obs_surface_thickness_enable,
                obs_surface_thickness_sigma_m,
                obs_surface_thickness_foam_sigma_m,
                obs_nonstationary_enable,
                obs_nonstationary_field_scale_xy,
                obs_nonstationary_burst_gain,
                obs_nonstationary_roughness_sigma_m,
                obs_air_noise_enable,
                obs_air_noise_ratio,
                obs_air_noise_count,
                obs_air_noise_z_range,
                obs_air_noise_cluster_spread_xy,
                obs_air_noise_forward_bias,
                obs_air_noise_crest_offset_z,
            )
        if rot_enable:
            pts = _apply_rotation(pts, rot_current)
        if fixed_transform_enable:
            pts = _apply_fixed_transform(pts)
        header = rospy.Header()
        header.stamp = rospy.Time.now()
        header.frame_id = frame_id
        cloud = pc2.create_cloud(header, fields, pts)
        pub.publish(cloud)
        # 发布生成端波浪参数（每个分量: amp, wl, period, dir_deg, phase0）
        if pub_params.get_num_connections() > 0:
            msg_params = Float32MultiArray()
            n_comp = len(comps_pub)
            msg_params.layout.dim = [
                MultiArrayDimension(label="components", size=n_comp, stride=n_comp * 5),
                MultiArrayDimension(label="amp_wl_period_dir_phase0", size=5, stride=5),
            ]
            flat = []
            for amp, wl, period, direction_deg, phase0 in comps_pub:
                flat.extend([float(amp), float(wl), float(period), float(direction_deg), float(phase0)])
            msg_params.data = flat
            pub_params.publish(msg_params)
        # 发布生成端统计量（有义波高、谱峰周期、浪向）
        if pub_summary.get_num_connections() > 0:
            msg_summary = Float32MultiArray()
            msg_summary.layout.dim = [
                MultiArrayDimension(label="Hs_Tp_DirMean", size=3, stride=3)
            ]
            msg_summary.data = [float(hs_gen), float(tp_gen), float(dir_mean_gen)]
            pub_summary.publish(msg_summary)
        # 发布生成端时域有义波高真值（H1/3）
        if pub_h13.get_num_connections() > 0:
            msg_h13 = Float32MultiArray()
            msg_h13.layout.dim = [
                MultiArrayDimension(label="H13_truth_m", size=1, stride=1)
            ]
            msg_h13.data = [float(hs_h13_gen)]
            pub_h13.publish(msg_h13)
        msg = Imu()
        msg.header.stamp = header.stamp
        msg.header.frame_id = frame_id
        if rot_enable and rot_publish is not None:
            roll_deg, pitch_deg, yaw_deg = float(rot_publish[0]), float(rot_publish[1]), 0.0
        else:
            roll_deg, pitch_deg, yaw_deg = 0.0, 0.0, 0.0
        qx, qy, qz, qw = _rpy_deg_to_quaternion(roll_deg, pitch_deg, yaw_deg)
        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw
        pub_rot.publish(msg)

        now_sec = rospy.Time.now().to_sec()
        if (now_sec - last_image_name_pub_sec) >= image_name_period:
            ts_ms = int(now_sec * 1000.0)
            pub_image_name.publish(String(data=f"{ts_ms}.jpg"))
            last_image_name_pub_sec = now_sec
        rate.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
