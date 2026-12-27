# -*- coding: utf-8 -*-
"""P09 轨迹误差指标（纯 numpy，可离线单测；ROS 节点复用同一口径）。

修复点：旧实现比较“估计位移模长”和“真值位移模长”，方向相反（东 1 m vs 北 1 m）
会得到 0 误差。这里始终比较向量差，并报告 ATE/RPE/端点/高度/侧面/航向误差。
"""
from __future__ import annotations

import math
from typing import Optional

import numpy as np


def _wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def evaluate_trajectory(est, truth, times=None, *, align: str = "start_translation",
                        rpe_delta_s: float = 1.0, min_distance_m: float = 0.2,
                        min_duration_s: float = 0.5, min_overlap_ratio: float = 0.8,
                        est_yaw=None, truth_yaw=None) -> dict:
    """est/truth: [N,3] positions (same order/time). Return metrics + validity.

    align:
      start_translation — 用起始时刻的平移差把估计对齐到真值（保留旋转误差）
      none              — 不对齐
    """
    est = np.asarray(est, dtype=float)
    truth = np.asarray(truth, dtype=float)
    errors = []
    if est.ndim != 2 or truth.ndim != 2 or est.shape[1] != 3 or truth.shape[1] != 3:
        return {"valid": False, "errors": ["bad_shape"]}
    if len(est) < 2 or len(est) != len(truth):
        return {"valid": False, "errors": ["no_data_or_length_mismatch"], "samples": int(len(est))}
    if not (np.isfinite(est).all() and np.isfinite(truth).all()):
        return {"valid": False, "errors": ["non_finite"]}
    if times is None:
        times = np.arange(len(truth), dtype=float)
    times = np.asarray(times, dtype=float)
    if times.shape != (len(truth),) or not np.isfinite(times).all():
        return {"valid": False, "errors": ["bad_times"]}
    if (np.diff(times) <= 0).any():
        return {"valid": False, "errors": ["times_not_increasing"]}
    duration = float(times[-1] - times[0])
    truth_path = float(np.sum(np.linalg.norm(np.diff(truth, axis=0), axis=1)))
    if duration < min_duration_s:
        errors.append("short_duration")
    if truth_path < min_distance_m:
        errors.append("short_trajectory")
    if duration <= 0 or duration < rpe_delta_s:
        errors.append("insufficient_time_overlap")

    offset = est[0] - truth[0] if align == "start_translation" else np.zeros(3)
    aligned = est - offset
    delta = aligned - truth
    ate = np.linalg.norm(delta, axis=1)
    ate_rmse = float(np.sqrt(np.mean(ate ** 2)))
    ate_p95 = float(np.percentile(ate, 95))

    # RPE：相隔 ≈rpe_delta_s 的位姿对，比较向量位移差（不是模长差）。
    rpe = []
    j = 0
    for i in range(len(times)):
        if j < i + 1:
            j = i + 1
        while j < len(times) and times[j] - times[i] < rpe_delta_s:
            j += 1
        if j < len(times) and times[j] - times[i] <= rpe_delta_s * 1.5:
            d_est = aligned[j] - aligned[i]
            d_truth = truth[j] - truth[i]
            rpe.append(float(np.linalg.norm(d_est - d_truth)))
    rpe_rms = float(np.sqrt(np.mean(np.square(rpe)))) if rpe else None

    endpoint = float(np.linalg.norm(aligned[-1] - truth[-1]))
    height = delta[:, 2]
    height_rmse = float(np.sqrt(np.mean(height ** 2)))

    out = {
        "valid": not errors,
        "errors": errors,
        "alignment": align,
        "start_offset": [float(v) for v in offset],
        "samples": int(len(est)), "duration_s": duration, "truth_path_m": truth_path,
        "ate_rmse_m": ate_rmse, "ate_p95_m": ate_p95, "ate_max_m": float(ate.max()),
        "rpe_translation_rms_m": rpe_rms, "rpe_pairs": len(rpe),
        "endpoint_error_m": endpoint,
        "height_rmse_m": height_rmse,
        "displacement_magnitude_error_m": float(abs(np.linalg.norm(aligned[-1] - aligned[0])
                                                    - np.linalg.norm(truth[-1] - truth[0]))),
    }
    if est_yaw is not None and truth_yaw is not None:
        ey, ty = np.asarray(est_yaw, float), np.asarray(truth_yaw, float)
        if len(ey) == len(est) and len(ty) == len(truth):
            herr = _wrap(ey - ty)
            out["heading_rmse_rad"] = float(np.sqrt(np.mean(herr ** 2)))
            out["heading_max_rad"] = float(np.max(np.abs(herr)))
        else:
            errors.append("yaw_length_mismatch")
            out["valid"] = False
    return out


def lateral_error_m(est, truth, truth_yaw) -> Optional[np.ndarray]:
    """位置误差在真值车体左向的投影（用于通道中线偏差验收）。"""
    est = np.asarray(est, float); truth = np.asarray(truth, float); yaw = np.asarray(truth_yaw, float)
    if est.shape != truth.shape or len(est) != len(yaw):
        return None
    d = est - truth
    left = np.stack([-np.sin(yaw), -np.cos(yaw)], axis=1)  # web: yaw=0 北，左=西
    # 只取水平面；调用方可传 2D/3D
    return np.sum(d[:, :2] * left, axis=1)


def check_pair_contradiction():
    """文档/验收用：真值向东 1m，估计向北 1m，位移模长差为 0 但指标必须报错。"""
    truth = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
    est = np.array([[0.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
    out = evaluate_trajectory(est, truth, [0.0, 1.0], min_distance_m=0.1, min_duration_s=0.2)
    return out
