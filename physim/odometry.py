# -*- coding: utf-8 -*-
"""四舵轮本体的 proprioceptive 里程计（P09 的仿真内部估计器）。

只消费“属于本车自己的传感器”：
  * 四个轮子的转向角/轮速编码器（MuJoCo 关节位置/速度，作为编码器读数）；
  * 装在车体上的 IMU 陀螺仪（由 full_field 场景中的 gyro sensor 给出角速度）。

不读取 data.xpos / data.xmat / 场景种子 / 裁判事件。起点来自人工摆车校准
（调用方显式给出 anchor），这是规则允许的静态信息。

这不是 LiDAR 定位，也不是 FAST-LIVO：仓库这里没有运行 ROS 图。它的作用是把
integrated_loop.py 从“直接用真值 + 高斯噪声”替换成真正的传感器积分估计器，
并把剩余误差如实记录。真实外定位（P09 的 BLOCKED 项）仍需 ROS/录包环境。
"""
from __future__ import annotations

import math
from typing import Iterable, Sequence

import numpy as np


def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def quat_to_mat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q / (np.linalg.norm(q) or 1.0)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def yaw_quat(yaw: float) -> np.ndarray:
    return np.array([math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)])


class ProprioceptiveOdometry:
    """Wheel-encoder + IMU dead-reckoning with an explicitly given start anchor."""

    def __init__(self, start_xyz: Sequence[float], *, start_yaw: float = 0.0,
                 wheel_radius: float = 0.065, modules: Iterable[tuple] = None,
                 wheel_noise: float = 0.0, gyro_noise: float = 0.0, seed: int = 0):
        self.p = np.asarray(start_xyz, dtype=float).copy()
        self.q = yaw_quat(start_yaw)
        self.radius = float(wheel_radius)
        self.modules = list(modules) if modules is not None else [
            (x, y) for x in (.21, -.21) for y in (.185, -.185)
        ]
        self.wheel_noise = float(wheel_noise)
        self.gyro_noise = float(gyro_noise)
        self.rng = np.random.default_rng(seed)
        self.p_stamp = 0.0
        self.last_wheel_body = np.zeros(2)

    def _wheel_body_velocity(self, wheel_speeds: Sequence[float], steer: Sequence[float]) -> np.ndarray:
        """Average the four rolling constraints, expressed in the body frame."""
        vs = []
        for w, a in zip(wheel_speeds, steer):
            ww = float(w) * self.radius
            if self.wheel_noise > 0:
                ww += self.rng.normal(0.0, self.wheel_noise)
            c, s = math.cos(float(a)), math.sin(float(a))
            vs.append((ww * c, ww * s))
        return np.mean(np.asarray(vs), axis=0) if vs else np.zeros(2)

    def update(self, dt: float, *, wheel_speeds: Sequence[float], steer: Sequence[float],
               gyro: Sequence[float]) -> None:
        """Integrate one sensor period (use the exact simulation dt, not wall clock)."""
        if dt <= 0 or not math.isfinite(dt):
            return
        g = np.asarray(gyro, dtype=float)
        if self.gyro_noise > 0:
            g = g + self.rng.normal(0.0, self.gyro_noise, 3)
        ang = float(np.linalg.norm(g)) * dt
        if ang > 1e-12:
            axis = g / np.linalg.norm(g)
            dq = np.concatenate(([math.cos(ang / 2)], math.sin(ang / 2) * axis))
            self.q = quat_mul(self.q, dq)
            self.q /= np.linalg.norm(self.q)
        vb = self._wheel_body_velocity(wheel_speeds, steer)
        self.last_wheel_body = vb
        vw = quat_to_mat(self.q) @ np.array([vb[0], vb[1], 0.0])
        self.p = self.p + vw * dt

    def pose(self, stamp: float, route):
        """Route-local Pose (same interface the Ramp controller already consumes)."""
        return route.pose(stamp, self.p, quat_to_mat(self.q))

    @property
    def xyz(self) -> np.ndarray:
        return self.p.copy()

    @property
    def rot(self) -> np.ndarray:
        return quat_to_mat(self.q)


def angular_rate_quat(q: np.ndarray, gyro: np.ndarray, dt: float) -> np.ndarray:
    """Expose quaternion integration for test/inspection (no hidden truth)."""
    g = np.asarray(gyro, dtype=float)
    n = float(np.linalg.norm(g))
    if n < 1e-12:
        return q
    axis = g / n
    dq = np.concatenate(([math.cos(n * dt / 2)], math.sin(n * dt / 2) * axis))
    out = quat_mul(q, dq)
    return out / np.linalg.norm(out)


__all__ = ["ProprioceptiveOdometry", "quat_to_mat", "quat_mul", "yaw_quat"]
