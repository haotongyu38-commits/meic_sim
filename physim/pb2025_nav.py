# -*- coding: utf-8 -*-
"""PB2025 / SMBU-PolarBear-Robotics-Team `pb_omni_pid_pursuit_controller` 适配。

来源（用户仓库）:
  https://github.com/haotongyu38-commits/nvwa-pb2025-pb_omni_pid_pursuit_controller
  branch nvwa/w1-customization, upstream b542c5794b91 (2025-11-25)
移植部分：src/omni_pid_pursuit_controller.cpp 的 computeVelocityCommands /
getLookAheadPoint / circleSegmentIntersection / PID / approach velocity scaling,
以及 src/pid.cpp 的 PID。没有 ROS 2 / Nav2 环境，因此这里接受显式 waypoint 路径
（代替 Nav2 global plan）并直接给 MuJoCo 四舵轮发 body twist；控制算法与参数
默认值保持 PB2025 的语义（translation kp3/ki.1/kd.3, lookahead .3, ...）。

未移植：Nav2 costmap collision check / TF2 / path planner / curvature limitation
（当前 L1 直线/少量 waypoint 路径）；这些在 ROS 2 节点里仍由原包负责。
"""
from __future__ import annotations

import math

import numpy as np


class PID:
    """exact port of include/pb_omni_pid_pursuit_controller/pid.hpp + src/pid.cpp."""

    def __init__(self, dt, max_, min_, kp, kd, ki):
        self.dt, self.max, self.min = float(dt), float(max_), float(min_)
        self.kp, self.kd, self.ki = float(kp), float(kd), float(ki)
        self.pre_error = 0.0
        self.integral = 0.0

    def calculate(self, set_point, pv=0.0):
        error = float(set_point) - float(pv)
        p_out = self.kp * error
        self.integral += error * self.dt
        i_out = self.ki * self.integral
        if self.integral > 1:
            self.integral = 1.0
        elif self.integral < -1:
            self.integral = -1.0
        d_out = self.kd * (error - self.pre_error) / self.dt
        output = p_out + i_out + d_out
        if output > self.max:
            output = self.max
        elif output < self.min:
            output = self.min
        self.pre_error = error
        return output


class PB2025OmniPursuit:
    """Waypoint path -> body-frame omni twist, following PB2025 omni PID pursuit."""

    def __init__(self, *, control_dt=.05, translation_kp=3.0, translation_ki=.1,
                 translation_kd=.3, rotation_kp=3.0, rotation_ki=.1, rotation_kd=.3,
                 enable_rotation=True, lookahead_dist=.3, use_velocity_scaled_lookahead=True,
                 min_lookahead_dist=.2, max_lookahead_dist=1.0, lookahead_time=1.0,
                 use_interpolation=True, use_rotate_to_heading=True,
                 use_rotate_to_heading_threshold=.1, min_approach_linear_velocity=.05,
                 approach_velocity_scaling_dist=.6, v_linear_min=-.16, v_linear_max=.16,
                 v_angular_min=-.35, v_angular_max=.35):
        self.dt = float(control_dt)
        self.lookahead_dist = float(lookahead_dist)
        self.use_velocity_scaled = bool(use_velocity_scaled_lookahead)
        self.min_lookahead = float(min_lookahead_dist)
        self.max_lookahead = float(max_lookahead_dist)
        self.lookahead_time = float(lookahead_time)
        self.use_interpolation = bool(use_interpolation)
        self.use_rotate_to_heading = bool(use_rotate_to_heading)
        self.rotate_threshold = float(use_rotate_to_heading_threshold)
        self.min_approach = float(min_approach_linear_velocity)
        self.approach_dist = float(approach_velocity_scaling_dist)
        self.enable_rotation = bool(enable_rotation)
        self.v_lin_min, self.v_lin_max = float(v_linear_min), float(v_linear_max)
        self.v_ang_min, self.v_ang_max = float(v_angular_min), float(v_angular_max)
        self.move_pid = PID(self.dt, self.v_lin_max, self.v_lin_min,
                            translation_kp, translation_kd, translation_ki)
        self.heading_pid = PID(self.dt, self.v_ang_max, self.v_ang_min,
                               rotation_kp, rotation_kd, rotation_ki)
        self.plan = []       # world points
        self.goal_yaw = 0.0

    def set_plan(self, plan_xy, goal_yaw=0.0):
        self.plan = [(float(p[0]), float(p[1])) for p in plan_xy]
        self.goal_yaw = float(goal_yaw)

    @staticmethod
    def _wrap(a):
        return math.atan2(math.sin(a), math.cos(a))

    def _lookahead(self, lookahead, tplan):
        # transformed path from robot origin; interpolate where distance == lookahead
        idx = None
        for i, (x, y) in enumerate(tplan):
            if math.hypot(x, y) >= lookahead:
                idx = i
                break
        if idx is None:
            return tplan[-1]
        if self.use_interpolation and idx > 0:
            x1, y1 = tplan[idx - 1]; x2, y2 = tplan[idx]
            dx, dy = x2 - x1, y2 - y1
            dr2 = dx * dx + dy * dy
            d = x1 * y2 - x2 * y1
            d1 = x1 * x1 + y1 * y1; d2 = x2 * x2 + y2 * y2
            dd = d2 - d1
            if dr2 > 1e-12 and lookahead * lookahead * dr2 - d * d >= 0:
                s = math.sqrt(max(0.0, lookahead * lookahead * dr2 - d * d))
                px = (d * dy + math.copysign(1.0, dd) * dx * s) / dr2
                py = (-d * dx + math.copysign(1.0, dd) * dy * s) / dr2
                return px, py
        return tplan[idx]

    def compute(self, pose, velocity=(0.0, 0.0, 0.0)):
        """pose=(x,y,yaw) world; velocity=(vx,vy,wz) body; returns body twist."""
        if not self.plan:
            return 0.0, 0.0, 0.0
        x, y, yaw = [float(v) for v in pose]
        c, s = math.cos(yaw), math.sin(yaw)
        # transform global plan into base frame
        tplan = [(c * (px - x) + s * (py - y), -s * (px - x) + c * (py - y))
                 for px, py in self.plan]
        if not tplan:
            return 0.0, 0.0, 0.0
        # path pruning (C++ transformGlobalPlan erases passed poses): drop prefix up
        # to the closest path pose so lookahead never picks a point behind the robot.
        ci = min(range(len(tplan)), key=lambda i: tplan[i][0] ** 2 + tplan[i][1] ** 2)
        tplan = tplan[ci:]
        vx, vy, wz = [float(v) for v in velocity]
        if self.use_velocity_scaled:
            lookahead = min(self.max_lookahead, max(self.min_lookahead,
                                                    math.hypot(vx, vy) * self.lookahead_time))
        else:
            lookahead = self.lookahead_dist
        cx, cy = self._lookahead(lookahead, tplan)
        lin_dist = math.hypot(cx, cy)
        theta_dist = math.atan2(cy, cx)
        angle_to_goal = self._wrap(self.goal_yaw - yaw)
        if self.use_rotate_to_heading and abs(angle_to_goal) > self.rotate_threshold:
            lin_dist = 0.0
        lin = self.move_pid.calculate(lin_dist, 0.0)
        ang = self.heading_pid.calculate(angle_to_goal, 0.0) if self.enable_rotation else 0.0
        # approach velocity scaling: remaining path length < approach_dist -> decay
        remaining = math.hypot(tplan[0][0], tplan[0][1])
        for i in range(1, len(tplan)):
            remaining += math.hypot(tplan[i][0] - tplan[i - 1][0], tplan[i][1] - tplan[i - 1][1])
        if remaining < self.approach_dist:
            last = tplan[-1]
            distance_to_last = math.hypot(last[0], last[1])
            factor = distance_to_last / max(1e-9, self.approach_dist)
            unbounded = lin * factor
            lin = self.min_approach if abs(unbounded) < self.min_approach else unbounded
        lin = min(self.v_lin_max, max(self.v_lin_min, lin))
        ang = min(self.v_ang_max, max(self.v_ang_min, ang))
        return lin * math.cos(theta_dist), lin * math.sin(theta_dist), ang
