#!/usr/bin/env python3
"""可视化：四舵轮 BR（复用 ramp_mujoco 几何）+ 2.5D 坡道导航（Ramp 控制器）。

弹出 MuJoCo 视窗，实时看这台车用「向下雷达 → 2.5D 地形 → 坡道攀爬」闭环
从坡底开上坡顶。鼠标左键转视角、滚轮缩放、右键平移。
"""
import math
import sys
from collections import deque
from pathlib import Path

import mujoco as mj
import mujoco.viewer  # noqa: F401  MuJoCo 3.x 不会自动导入 viewer 子模块
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros/meic_livo"))
sys.path.insert(0, str(ROOT / "sim"))

from meic_livo.ramp import Ramp, ZERO, load_route          # noqa: E402
from meic_livo.protocol import CommandDecoder              # noqa: E402
from ramp_mujoco import (Case, Scanner, drive, scene,      # noqa: E402
                         CONFIG, DT, RADIUS)


def main(case_name="up"):
    case = next(c for c in [Case("up"), Case("down", True)] if c.name == case_name)
    direction = 1 if case_name == "up" else -1
    r = load_route(CONFIG, "up" if direction > 0 else "down", training=True)
    ctrl = Ramp(r)
    rng = np.random.default_rng(7)
    model = mj.MjModel.from_xml_string(scene(case))
    data = mj.MjData(model)

    yaw = r.heading + case.heading
    data.qpos[:7] = [r.origin[0] - direction * 0.51, case.offset * direction,
                     r.origin[2] + 0.121, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    mj.mj_step(model, data, nstep=100)

    scanner = Scanner(rng, case.fault == "upright")
    decoder = CommandDecoder()
    pending = deque([ZERO] * case.delay)
    applied = ZERO
    hold = None
    command = ZERO
    last_pose = None
    scan_queue, pose_queue = deque(), deque()
    finished = False

    with mj.viewer.launch_passive(model, data) as viewer:
        # 默认视角：看坡道侧面（车从坡底向 +x 爬升）
        viewer.cam.lookat[:] = [1.7, 0.0, 0.35]
        viewer.cam.distance = 5.2
        viewer.cam.azimuth = 100
        viewer.cam.elevation = -18

        print("四舵轮 BR + 2.5D 坡道导航。按 Esc/关窗结束。", flush=True)
        for k in range(round(48 / DT)):
            t = k * DT
            now = 1.0 + t
            xyz = data.xpos[1]
            rot = data.xmat[1].reshape(3, 3)

            if k % 20 == 0:
                scan_queue.append((k + 12, now, scanner.scan(model, data, case)))
            if scan_queue and scan_queue[0][0] <= k:
                _, ts, points = scan_queue.popleft()
                ctrl.terrain.observe(ts, points)

            if k % 8 == 0:
                estimate = xyz.copy()  # 可视化不注入噪声
                pose_queue.append((k + 8, r.pose(now, estimate, rot)))
                if pose_queue and pose_queue[0][0] <= k:
                    _, last_pose = pose_queue.popleft()
                command = ctrl.tick(now, last_pose, True)
                pending.append(decoder.feed(command.wire(k // 8))[0].drive)
                applied = pending.popleft()

                if ctrl.phase in ("DONE", "FAULT"):
                    finished = True
                if ctrl.phase == "WAIT" and t > 4.0:
                    finished = True

            if applied != ZERO:
                hold = None
            elif hold is None:
                hold = data.qpos[8::2].copy()
            drive(data, applied, hold)
            mj.mj_step(model, data)

            if k % 400 == 0:
                s = direction * (xyz[0] - r.origin[0])
                print(f"t={t:5.2f}s 相位={ctrl.phase:<6} s={s:5.2f}m z={xyz[2]:4.2f}m "
                      f"cmd={command[0]:+.2f}", flush=True)

            viewer.sync()
            if not viewer.is_running() or finished:
                break

        print(f"结束：相位={ctrl.phase} 原因={ctrl.reason}", flush=True)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "up")
