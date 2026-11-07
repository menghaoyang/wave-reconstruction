#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""纯 NumPy 的 LSE 波面残差影子分类器。"""
from dataclasses import dataclass
import math
from typing import Dict, Tuple

import numpy as np

WAVE_LIKE = np.uint8(0)
NOISE_CANDIDATE = np.uint8(1)
UNKNOWN = np.uint8(2)


@dataclass(frozen=True)
class NoiseShadowConfig:
    residual_threshold_sigma: float = 3.0
    uncertainty_floor_m: float = 0.05
    support_radius_m: float = 1.1
    min_wave_support: int = 2
    cluster_radius_m: float = 0.7
    cluster_min_size: int = 3
    max_model_age_sec: float = 2.0
    max_rss_norm: float = 0.6


def _unknown_result(n: int, reason: str) -> Tuple[np.ndarray, Dict[str, float]]:
    labels = np.full((n,), UNKNOWN, dtype=np.uint8)
    return labels, {
        "model_valid": False,
        "reason": str(reason),
        "rss_norm": float("nan"),
        "n_input": int(n),
        "n_candidate": 0,
        "n_unknown": int(n),
        "candidate_ratio": 0.0,
        "positive_residual_p50_m": float("nan"),
        "positive_residual_p95_m": float("nan"),
    }


def classify_noise_candidates(xyz: np.ndarray, eta_hat: np.ndarray,
                              residual_scale_m: float, model_valid: bool,
                              model_age_sec: float, rss_norm: float,
                              config: NoiseShadowConfig):
    """对一帧逐点分类；低置信或模型失效时 fail-open 为 UNKNOWN。

    高于预测面的点只有在附近存在波面支持点，或属于一个足够大的高残差簇时
    才标为 ``NOISE_CANDIDATE``。孤立高残差但缺少局部参照的点保留为 UNKNOWN。
    """
    try:
        points = np.asarray(xyz, dtype=np.float64)
    except (TypeError, ValueError):
        return _unknown_result(0, "invalid_xyz")
    if points.ndim != 2 or points.shape[1] < 3:
        n = int(points.shape[0]) if points.ndim == 2 else 0
        return _unknown_result(n, "invalid_xyz_shape")
    n = int(points.shape[0])
    if n == 0:
        return _unknown_result(0, "empty_frame")
    try:
        surface = np.asarray(eta_hat, dtype=np.float64).reshape(-1)
    except (TypeError, ValueError):
        return _unknown_result(n, "invalid_surface_prediction")
    if surface.size != n:
        return _unknown_result(n, "surface_length_mismatch")
    if not bool(model_valid):
        return _unknown_result(n, "model_invalid")
    if not (math.isfinite(float(model_age_sec)) and 0.0 <= float(model_age_sec)
            <= float(config.max_model_age_sec)):
        return _unknown_result(n, "model_stale")
    if not (math.isfinite(float(rss_norm)) and float(rss_norm) <= float(config.max_rss_norm)):
        return _unknown_result(n, "model_rss_invalid")
    if not math.isfinite(float(residual_scale_m)) or float(residual_scale_m) < 0.0:
        return _unknown_result(n, "residual_scale_invalid")
    if (float(config.residual_threshold_sigma) <= 0.0
            or float(config.uncertainty_floor_m) <= 0.0
            or float(config.support_radius_m) < 0.0
            or float(config.cluster_radius_m) < 0.0
            or int(config.min_wave_support) < 0
            or int(config.cluster_min_size) < 1):
        return _unknown_result(n, "invalid_config")

    labels = np.full((n,), UNKNOWN, dtype=np.uint8)
    valid = np.isfinite(points[:, :3]).all(axis=1) & np.isfinite(surface)
    scale = max(float(residual_scale_m), float(config.uncertainty_floor_m))
    residual = points[:, 2] - surface
    score = residual / scale
    threshold = float(config.residual_threshold_sigma)
    high = valid & (score >= threshold)
    ordinary = valid & ~high
    labels[ordinary] = WAVE_LIKE

    valid_ids = np.flatnonzero(valid)
    if valid_ids.size == 0:
        return _unknown_result(n, "no_finite_points")
    delta_xy = points[valid_ids, None, :2] - points[None, valid_ids, :2]
    dist2 = np.sum(delta_xy * delta_xy, axis=2)
    local_high = high[valid_ids]
    local_ordinary = ordinary[valid_ids]
    support_r2 = float(config.support_radius_m) ** 2
    cluster_r2 = float(config.cluster_radius_m) ** 2
    for local_i, raw_i in enumerate(valid_ids):
        if not high[raw_i]:
            continue
        nearby = dist2[local_i]
        wave_support = int(np.count_nonzero((nearby <= support_r2) & local_ordinary))
        high_cluster = int(np.count_nonzero((nearby <= cluster_r2) & local_high))
        if (wave_support >= int(config.min_wave_support)
                or high_cluster >= int(config.cluster_min_size)):
            labels[raw_i] = NOISE_CANDIDATE

    candidate = labels == NOISE_CANDIDATE
    unknown = labels == UNKNOWN
    positive = residual[valid & (residual > 0.0)]
    return labels, {
        "model_valid": True,
        "reason": "ok",
        "rss_norm": float(rss_norm),
        "n_input": n,
        "n_candidate": int(np.count_nonzero(candidate)),
        "n_unknown": int(np.count_nonzero(unknown)),
        "candidate_ratio": float(np.count_nonzero(candidate)) / float(n),
        "positive_residual_p50_m": float(np.percentile(positive, 50)) if positive.size else float("nan"),
        "positive_residual_p95_m": float(np.percentile(positive, 95)) if positive.size else float("nan"),
    }


def select_shadow_points(xyz: np.ndarray, labels: np.ndarray):
    """选择分析分支输入；仅去掉噪点候选，波面与未知点都保留。"""
    points = np.asarray(xyz)
    point_labels = np.asarray(labels, dtype=np.uint8).reshape(-1)
    if points.ndim != 2 or points.shape[1] < 3:
        raise ValueError("xyz must have shape (N, >=3)")
    if point_labels.size != points.shape[0]:
        raise ValueError("labels length must match xyz row count")
    if np.any(point_labels > int(UNKNOWN)):
        raise ValueError("labels contain an unknown class id")
    keep = point_labels != NOISE_CANDIDATE
    indices = np.flatnonzero(keep).astype(np.int64)
    return np.asarray(points[keep, :3], dtype=np.float64).copy(), indices


def calibrate_residual_threshold(clean_scores: np.ndarray,
                                 target_fpr: float = 0.01) -> float:
    """用独立 clean calibration scores 的经验上分位数冻结残差阈值。"""
    target_fpr = float(target_fpr)
    if not (math.isfinite(target_fpr) and 0.0 < target_fpr < 1.0):
        raise ValueError("target_fpr must be between 0 and 1")
    scores = np.asarray(clean_scores, dtype=np.float64).reshape(-1)
    scores = scores[np.isfinite(scores)]
    if scores.size == 0:
        raise ValueError("clean_scores must contain at least one finite value")
    return float(np.quantile(scores, 1.0 - target_fpr, interpolation="higher"))
