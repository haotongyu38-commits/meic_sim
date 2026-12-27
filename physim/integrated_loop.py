# -*- coding: utf-8 -*-
"""单进程全链路闭环：meic_livo Ramp 导航控制器 → MEIC v2 串口 → 虚拟 MCU → 四舵轮底盘。

在 1:1 全场地（physim/full_field.py）上，跑 meic_livo 的坡道控制器，串口走完整
Link(上位机) → bytes → VirtualMCU(下位机) 链路，驱动四舵轮爬坡到 L1。
严格分离：控制器只吃「雷达点云 + 带噪声位姿估计」（观测）；底盘真值仅用于离线对照。
"""
import importlib.util
import math
import os
import sys
from collections import deque
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path("/data/workspace/meic_sim")
MEIC = Path("/data/workspace/meic_livo/ros/meic_livo")
for p in (str(ROOT), str(ROOT / "physim"), str(MEIC)):
    if p not in sys.path:
        sys.path.insert(0, p)

from meic_livo.ramp import Ramp, load_route, ZERO  # noqa: E402
from meic_livo.protocol import Link, Flag  # noqa: E402
from meic_livo.calibration import wrap  # noqa: E402
from mcu import VirtualMCU  # noqa: E402
from full_field import scene, spawn_at_ramp_bottom, drive, RADIUS, MODULES  # noqa: E402

# 复用 ramp_mujoco 的 Scanner（MuJoCo 射线 LiDAR）
_spec = importlib.util.spec_from_file_location(
    "rm", "/data/workspace/meic_livo/sim/ramp_mujoco.py")
rm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(rm)

CONFIG = Path("/data/workspace/meic_livo/ros/meic_livo/config/ramp.example.yaml")
DT = 0.0025


def run_integrated(seed=7, trace=None):
    r = load_route(CONFIG, "up", training=True)
    ctrl = Ramp(r)
    rng = np.random.default_rng(seed)
    model = mj.MjModel.from_xml_string(scene())
    data = mj.MjData(model)
    base_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, "base")
    spawn_at_ramp_bottom(data)
    mj.mj_step(model, data, nstep=200)

    scanner = rm.Scanner(rng, False)
    link = Link(timeout=0.15)
    mcu = VirtualMCU(sim_cmd_sink=None)
    pending = deque([ZERO] * 2)
    last_pose = None
    outcome = "WAIT"
    for k in range(round(48 / DT)):
        t = k * DT
        now = 1.0 + t
        xyz = data.xpos[base_id]
        rot = data.xmat[base_id].reshape(3, 3)
        # 观测：雷达点云（含噪声）+ 位姿估计（含噪声）
        if k % 20 == 0:
            ctrl.terrain.observe(now, scanner.scan(model, data, rm.Case('up')))
        if k % 8 == 0:
            estimate = xyz + rng.normal(0.0, 0.00045, 3)
            last_pose = r.pose(now, estimate, rot)
        # 决策/导航控制器 → Drive
        command = ctrl.tick(now, last_pose, True)
        # 串口：上位机 Link → 字节 → 虚拟 MCU（下位机）→ 底盘
        frame = link.issue(command, now)
        mcu.feed(frame)  # 虚拟 MCU 解码并回 STATUS（本闭环决策不依赖状态）
        # 虚拟 MCU 解码出的底盘指令（含原地转向角速度）
        pending.append((command.vx, command.vy,
                        {Flag.TURN_LEFT: 0.085, Flag.TURN_RIGHT: -0.085}.get(command.flag, 0.0)))
        applied = pending.popleft()
        drive(data, applied)
        mj.mj_step(model, data)
        if ctrl.phase in ("FAULT", "DONE"):
            outcome = ctrl.phase
            if command == ZERO:
                break
    return dict(outcome=outcome, reason=ctrl.reason, phase=ctrl.phase,
                x=float(xyz[0]), z=float(xyz[2]), base_z=float(data.qpos[2]))


if __name__ == "__main__":
    print(run_integrated())
