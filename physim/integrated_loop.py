# -*- coding: utf-8 -*-
"""单进程全链路闭环：Ramp 控制器 → MEIC v2 通信 → 虚拟 MCU → 四舵轮 BR → 传感器。

P02/P09 修正后的唯一运动路径：
  controller → Link.issue → 下行字节 (+传输故障) → CommandDecoder → VirtualMCU
  → MCU 输出（只有在许可/握手/超时状态允许时非零）→ drive() → 四舵轮关节
  反馈：轮编码器 + IMU gyro → ProprioceptiveOdometry → Pose → Ramp 控制器

- 控制器拿到的位姿来自本车 proprioceptive 估计器（不读 data.xpos/xmat）。
  手动起点 anchor 由 spawn_at_ramp_bottom 的摆车位置显式给出。
- data.xpos/qpos 只用于：传感器仿真（扫描/IMU/编码器读数）、MCU 的物理完成证据、
  以及事后评测；不进入控制器的“感知位姿”输入。
- 物理步长 0.0025 s，控制 50 Hz（每 8 步），扫描 20 Hz（每 20 步），状态帧 20-50 Hz。
- 每帧带仿真时间；传输延迟 6 ms（上行/下行）；MCU 独立 tick 超时 100 ms。
"""
from __future__ import annotations

import importlib.util
import math
import os
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

import mujoco as mj
import numpy as np

try:  # 包内 import
    from .paths import ROOT, ensure_meic_livo, resolve_meic_livo
    from .mcu import VirtualMCU
    from .full_field import scene, drive
    from .serial_sim import SimulatedTransport
    from .odometry import ProprioceptiveOdometry
    from .robot_profile import load_robot_profile
    from .sensor_extrinsics import load_sensor_extrinsics
    from .competition import scene as competition_scene
except ImportError:  # 直接把 physim 加入 sys.path / audit 的 exec 场景
    from paths import ROOT, ensure_meic_livo, resolve_meic_livo
    from mcu import VirtualMCU
    from full_field import scene, drive
    from serial_sim import SimulatedTransport
    from odometry import ProprioceptiveOdometry
    from robot_profile import load_robot_profile
    from sensor_extrinsics import load_sensor_extrinsics
    from competition import scene as competition_scene

ensure_meic_livo()
from meic_livo.ramp import Ramp, load_route, ZERO  # noqa: E402
from meic_livo.protocol import Link, Flag, Decoder, READY  # noqa: E402
from meic_livo.calibration import wrap  # noqa: E402

_livo_root, _livo_ros = resolve_meic_livo()
CONFIG = Path(os.environ.get("MEIC_RAMP_CONFIG", str(_livo_root / "ros/meic_livo/config/ramp.nuwa_v4.yaml")))
DT = 0.0025
CONTROL_EVERY = 8       # 50 Hz
SCAN_EVERY = 20         # 20 Hz
LINK_TIMEOUT = 0.15
MCU_TIMEOUT = 0.10
SPAWN = (-0.5, 0.0, 0.121)


def _load_scanner_module():
    path = _livo_root / "sim/ramp_mujoco.py"
    spec = importlib.util.spec_from_file_location("meic_ramp_mujoco", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_RM = None


def scanner_module():
    global _RM
    if _RM is None:
        _RM = _load_scanner_module()
    return _RM


@dataclass
class LoopResult(dict):
    """dict 子类，既能 r['outcome'] 也能 r.outcome 访问（兼容旧调用）。"""

    def __init__(self, **kwargs):
        super().__init__(**kwargs)

    def __getattr__(self, name):
        try:
            return self[name]
        except KeyError as exc:  # pragma: no cover
            raise AttributeError(name) from exc


def _status_brief(rep):
    if rep is None:
        return None
    return {
        "bits": int(rep.bits), "status": int(rep.status), "task": int(rep.task),
        "remaining": int(rep.remaining), "echo": int(rep.echo), "ack": int(rep.ack),
        "fault": int(rep.fault), "healthy": bool(rep.healthy),
    }


def _evidence_ramp(data, base_id, route, stable_since, now):
    """Virtual MCU 的物理完成证据：越沿、整车落地、收稳。只看本车低层测量。"""
    xyz = data.xpos[base_id]
    rot = data.xmat[base_id].reshape(3, 3)
    s, y = route.axes @ (xyz[:2] - route.origin[:2])
    pitch = math.asin(max(-1.0, min(1.0, float(rot[2, 0]))))
    speed = float(np.linalg.norm(data.qvel[:3]))
    landed = abs(float(xyz[2]) - (float(route.surface(route.run)) + route.base_z)) <= 0.055 and abs(pitch) <= 0.075
    past_edge = float(s) >= float(route.run) + route.length / 2
    stable_now = landed and abs(pitch) <= 0.055 and speed <= 0.035 and abs(float(y)) <= 0.06
    if stable_now:
        if stable_since is None:
            stable_since = now
    else:
        stable_since = None
    settled = stable_since is not None and now - stable_since >= 0.35
    return {"landed": bool(landed), "past_edge": bool(past_edge), "settled": bool(settled),
            "s": float(s), "y": float(y), "pitch": float(pitch), "speed": speed,
            "stable_since": stable_since}


def run_integrated(seed=7, trace=None, *, faults: Optional[dict] = None,
                   max_time_s: float = 48.0, pose_source: str = "odometry",
                   use_odometry: bool = None, odometry_noise: bool = True,
                   settle_after_success: bool = True, record_callback=None,
                   record_every: int = 40, world: str = "ramp",
                   route_config: str = None, spawn_s: float = -0.5,
                   scan_elevation=None, competition_visuals=True, direction="up",
                   spawn_lateral_m=0., spawn_yaw_error_rad=0., debug_cells=False, ramp_block=False) -> LoopResult:
    """跑一局坡道闭环，返回结果与（可选）逐控制帧 trace。

    faults:
      - down / up: callable(frame_index, t, bytes) -> bytes|list|None
      - down_latency_s / up_latency_s: float（默认 0.006）
    pose_source: 'odometry'（默认，轮编码器 + IMU 陀螺仪）或 'truth_noise'（仅对照调试）。
    """
    if use_odometry is not None:
        pose_source = "odometry" if use_odometry else "truth_noise"
    if pose_source not in ("odometry", "truth_noise"):
        raise ValueError("pose_source must be odometry or truth_noise")
    faults = dict(faults or {})

    rng = np.random.default_rng(seed)
    robot = load_robot_profile()
    extrinsics = load_sensor_extrinsics()
    route = load_route(Path(route_config) if route_config else CONFIG, direction, training=True)
    ctrl = Ramp(route)
    sx, sy = (float(v) for v in route.origin[:2] + route.axes.T @ [spawn_s, spawn_lateral_m])
    start_yaw = float(route.heading + spawn_yaw_error_rad)
    start_xyz = (sx, sy, float(route.origin[2]) + float(robot.base_z))
    if world == "competition":
        xml = competition_scene(
            robot, extrinsics, spawn=(sx, sy, start_yaw), visuals=competition_visuals,
            all_vehicles=competition_visuals, with_props=competition_visuals,
        )
        if ramp_block:
            # Anchored 350 mm collision fixture resting on the grade.
            bx, by = route.origin[:2] + route.axes[0]*.85
            bz = float(route.surface(.85))+.175*math.hypot(1.,route.rise/route.run)
            slope = math.atan2(route.rise,route.run)
            obstacle = (f'<body name="blocked_lane" pos="{bx} {by} {bz}" '
                        f'axisangle="{route.axes[0,1]} {-route.axes[0,0]} 0 {slope}">'
                        '<geom name="lane_block" type="box" size=".175 .175 .175" '
                        'rgba=".95 .22 .06 1" group="1" contype="2" conaffinity="3"/></body>')
            xml = xml.replace("</worldbody>", obstacle+"</worldbody>")
        model = mj.MjModel.from_xml_string(xml)
    else:
        if ramp_block:
            raise ValueError("ramp_block requires competition world")
        model = mj.MjModel.from_xml_string(scene(robot))
    data = mj.MjData(model)
    base_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, "base")
    from physim.competition import spawn_base
    spawn_base(data, sx, sy, start_xyz[2], start_yaw)
    mj.mj_step(model, data, nstep=200)
    if world == "competition":
        start_xyz = (float(data.qpos[0]), float(data.qpos[1]), float(data.qpos[2]))

    scan_origin = tuple(float(v) for v in extrinsics["frames"]["mid360_link"]["xyz_m"])
    if os.environ.get("MEIC_SCAN_ORIGIN_Z"):
        # 仅调试用覆盖；默认完全来自 config/sensor_extrinsics.yaml。
        scan_origin = (scan_origin[0], scan_origin[1], float(os.environ["MEIC_SCAN_ORIGIN_Z"]))
    if scan_elevation is None:
        scan_elevation = (-75.0, 15.0)  # mast-top MID360 sees ramp surface/top
    scanner = scanner_module().Scanner(rng, False, origin=scan_origin, body_id=base_id,
                                            elevation=tuple(scan_elevation) if scan_elevation else None)
    scan_case = scanner_module().Case(direction)
    transport = SimulatedTransport(
        down_latency=float(faults.get("down_latency_s", 0.006)),
        up_latency=float(faults.get("up_latency_s", 0.006)),
        down_fault=faults.get("down"),
        up_fault=faults.get("up"),
    )
    link = Link(timeout=LINK_TIMEOUT)
    mcu = VirtualMCU(sim_cmd_sink=None, lift_up=True, lift_down=True, tool=True,
                     timeout_s=MCU_TIMEOUT)
    decoder = Decoder()

    odo = ProprioceptiveOdometry(
        start_xyz, start_yaw=start_yaw,
        wheel_radius=robot.wheel_radius, modules=robot.modules,
        wheel_noise=0.004 if odometry_noise else 0.0,
        gyro_noise=0.0008 if odometry_noise else 0.0,
        seed=seed + 101,
    )
    gyro_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SENSOR, "imu_gyro")
    gyro_adr = int(model.sensor_adr[gyro_id]) if gyro_id >= 0 else -1

    trace_list = trace if isinstance(trace, list) else None
    control_records = []
    last_ev = None
    last_ready = False

    last_pose = None
    last_report = None
    last_report_at = None
    last_status_decode_at = None
    report_by_ack = {}
    last_reject = None
    link_error = None

    controller_started = False
    action_success = False
    discrete_used = False
    mcu_idle_after_success = False
    success_ack_at = None
    stop_after_success_sent = False
    final_stop_sequences = set()
    controller_done_at = None
    outcome = "RUNNING"
    failure_reason = ""
    stable_since = None
    stable_min = None
    max_s = 0.0
    max_truth_x = -1e9
    fault_first_t = None
    fault_first_x = None
    fault_first_s = None
    max_fault_excursion = 0.
    fault_settle_until = None
    stop_sent_for_fault = False
    crash = None
    ctrl_phase_before = None
    debug_window = None
    action_task = None
    last_scan_count = 0
    last_scan_pts = None

    def send_command(cmd, now, note=""):
        nonlocal last_reject
        try:
            frame = link.issue(cmd, now)
        except ValueError as exc:
            last_reject = f"{type(exc).__name__}: {exc}"
            return False
        transport.host_send(frame, now)
        sent_seq = (link.seq - 1) & 0xFFFF
        if note in ("stop_after_success", "stop_after_ramp_done", "stop_heartbeat"):
            final_stop_sequences.add(sent_seq)
        if trace_list is not None:
            trace_list.append({
                "kind": "control", "t": round(float(now), 5), "note": note,
                "seq": sent_seq, "flag": int(cmd.flag),
                "vx": float(cmd.vx), "vy": float(cmd.vy), "task": int(link.task),
                "running": bool(link.running),
            })
        return True

    loop_steps = int(round(max_time_s / DT))
    for k in range(loop_steps):
        t = k * DT
        now = 1.0 + t
        if crash:
            break

        # ---- 传感器（物理时间步）--------------------------------------
        gyro = data.sensordata[gyro_adr:gyro_adr + 3].copy() if gyro_adr >= 0 else np.zeros(3)
        wheel_speeds = [data.qvel[7 + 2 * i] for i in range(4)]
        steer = [data.qpos[7 + 2 * i] for i in range(4)]
        if pose_source == "odometry":
            odo.update(DT, wheel_speeds=wheel_speeds, steer=steer, gyro=gyro)

        # ---- 字节到达（仿真时间队列）----------------------------------
        for frame in mcu.tick(now):
            transport.mcu_send([frame], now)
        for raw in transport.deliver_down(now):
            for frame in mcu.feed(raw, now):
                transport.mcu_send([frame], now)
        for raw in transport.deliver_up(now):
            try:
                frames = decoder.feed(raw)
            except Exception as exc:  # noqa: BLE001
                link_error = f"decoder: {exc}"
                continue
            for _, seq, values in frames:
                last_status_decode_at = now
                try:
                    rep = link.accept(seq, values, now)
                except Exception as exc:  # noqa: BLE001
                    link_error = f"link.accept: {exc}"
                    last_reject = link_error
                    continue
                if rep is not None:
                    last_report = rep
                    last_report_at = now
                    report_by_ack[int(rep.ack)] = {
                        "t": float(now), "seq": int(seq), **_status_brief(rep)
                    }
                    if int(rep.ack) in report_by_ack and len(report_by_ack) > 128:
                        oldest = sorted(report_by_ack)[:32]
                        for key in oldest:
                            report_by_ack.pop(key, None)
                    if int(rep.status) == 2 and rep.task and rep.echo:
                        # 成功回执必须是本局同号 EXECUTE 的 ACK 且被 Link 验证接受。
                        action_success = True
                        success_ack_at = now
                        action_task = int(rep.task)
                    if rep.ack in final_stop_sequences and rep.healthy and rep.status == 0 and rep.task == 0:
                        mcu_idle_after_success = True

        if k % SCAN_EVERY == 0:
            if pose_source == "odometry":
                body = scanner.scan(model, data, scan_case, body_points=True)
                pts = body @ odo.rot.T + odo.xyz
            else:
                pts = scanner.scan(model, data, scan_case)
            last_scan_count = int(len(pts))
            last_scan_pts = pts
            ctrl.terrain.observe(now, pts)

        # ---- 控制周期 --------------------------------------------------
        if k % CONTROL_EVERY == 0:
            control_ticks = k // CONTROL_EVERY

            if pose_source == "odometry":
                last_pose = odo.pose(now, route)
            else:
                xyz = data.xpos[base_id]
                rot = data.xmat[base_id].reshape(3, 3)
                est = xyz + rng.normal(0.0, 0.00045, 3)
                last_pose = route.pose(now, est, rot)

            status_fresh = last_status_decode_at is not None and now - last_status_decode_at <= LINK_TIMEOUT + 1e-9
            report_fresh = last_report_at is not None and now - last_report_at <= LINK_TIMEOUT + 1e-9
            ready = bool(status_fresh and report_fresh and last_report is not None
                         and (last_report.bits & READY) and last_report.healthy)
            if not ready and action_task is None:
                controller_started = False

            # 控制器始终拿到真实推导的许可状态（不是常量 True）。
            ctrl_phase_before = ctrl.phase
            desired = ctrl.tick(now, last_pose, ready)
            if debug_cells and last_pose is not None:
                debug_window = ctrl.terrain.diagnostics(now, last_pose.s)

            # 物理完成证据 → VirtualMCU 只在证据齐全时 SUCCEEDED。
            ev = _evidence_ramp(data, base_id, route, stable_since, now)
            stable_since = ev.pop("stable_since")
            if stable_since is not None:
                stable_min = stable_since if stable_min is None else min(stable_min, stable_since)
            else:
                stable_min = None
            if (not action_success and mcu.status == 1 and mcu.executing
                    and mcu.task and last_report is not None and last_report.healthy):
                # 只是 MCU 本地确认；action_success 等 Link.accept 收到 SUCCEEDED 才置位。
                mcu.confirm(now, mcu.task, mcu.flag, ev)
            max_s = max(max_s, ev["s"])
            max_truth_x = max(max_truth_x, float(data.xpos[base_id][0]))
            if fault_first_s is not None:
                max_fault_excursion = max(max_fault_excursion, abs(ev["s"] - fault_first_s))
            last_ev = dict(ev)
            last_ready = bool(ready)

            # ---- 把控制器期望转成协议合法序列（请求零速→同号执行）----
            if ctrl.phase == "FAULT":
                outcome = "FAULT"
                failure_reason = ctrl.reason or "controller_fault"
                if fault_first_t is None:
                    fault_first_t = now
                    fault_first_x = float(data.xpos[base_id][0])
                    fault_first_s = ev["s"]
                    fault_settle_until = now + 2.0
                if not stop_sent_for_fault:
                    send_command(ZERO, now, "stop_after_fault")
                    stop_sent_for_fault = True
            elif action_success:
                # 收到被 Link 接受的 SUCCEEDED 回执后立即 STOP（协议要求）。
                # 之后继续用 STOP 心跳保持 MCU 同步，直到控制器也确认收稳。
                if not stop_after_success_sent:
                    send_command(ZERO, now, "stop_after_success")
                    stop_after_success_sent = True
                else:
                    send_command(ZERO, now, "stop_heartbeat")
                if ctrl.phase == "DONE" and mcu_idle_after_success:
                    outcome = "DONE"
            elif discrete_used and ctrl.phase == "DONE":
                # 机构动作：控制器认为已收稳但还没有拿到同号 SUCCEEDED。
                # 保持同号零速 EXECUTE，等 MCU 的物理证据回执；1.5s 仍无回执则失败。
                if controller_done_at is None:
                    controller_done_at = now
                if link.task and link.running:
                    send_command(Drive0(link.flag), now, "await_success_ack")
                else:
                    send_command(ZERO, now, "stop_without_success")
                if now - controller_done_at > 1.5:
                    outcome = "UNCONFIRMED"
                    failure_reason = "controller_done_without_mcu_success"
                    if not stop_sent_for_fault:
                        send_command(ZERO, now, "stop_unconfirmed")
                        stop_sent_for_fault = True
            elif ctrl.phase == "DONE":
                # 坡道是连续运动命令，协议里状态回 IDLE；成功由控制器位姿+稳定性
                # 判据决定，但仍必须 STOP，并等 MCU 回 IDLE 才算结束。
                if controller_done_at is None:
                    controller_done_at = now
                if not stop_after_success_sent:
                    send_command(ZERO, now, "stop_after_ramp_done")
                    stop_after_success_sent = True
                else:
                    send_command(ZERO, now, "stop_heartbeat")
                if mcu_idle_after_success and ev["landed"] and ev["past_edge"] and ev["settled"]:
                    outcome = "DONE"
                elif now - controller_done_at > 1.5:
                    outcome = "UNCONFIRMED"
                    failure_reason = "controller_done_without_stop_idle"
            elif not ready:
                # 未就绪：只发 STOP 对时；不把任何运动许可发给控制器/底盘。
                send_command(ZERO, now, "stop_handshake" if not controller_started else "stop_link_lost")
                if action_task is None and controller_started:
                    controller_started = False
            elif desired.flag in (Flag.RAMP_UP, Flag.RAMP_DOWN):
                if link.task:
                    send_command(ZERO, now, "stop_before_ramp")
                else:
                    send_command(desired, now, "ramp")
            elif desired.flag in (Flag.DRIVE, Flag.TURN_LEFT, Flag.TURN_RIGHT):
                if link.task:
                    send_command(ZERO, now, "stop_before_ground_drive")
                else:
                    send_command(desired, now, "drive")
            elif desired.flag == Flag.STOP:
                if link.task and link.running:
                    # SETTLE 阶段：同号 EXECUTE 零速，绝不能发 STOP 打断机构成功回执。
                    send_command(link_flag_drive(link), now, "execute_zero_same_task")
                else:
                    send_command(ZERO, now, "zero_idle")
            elif desired.flag in (Flag.RAMP_UP, Flag.RAMP_DOWN, Flag.STAIRS, Flag.LEDGE,
                                  Flag.STAIRS_DOWN, Flag.LEDGE_DOWN, Flag.ACQUIRE, Flag.PLACE):
                discrete_used = True
                if link.task == 0:
                    # 新动作：先零速 REQUEST；等 RUNNING 后再 EXECUTE。
                    send_command(Drive0(desired.flag), now, "request_zero")
                elif link.flag != desired.flag:
                    send_command(ZERO, now, "stop_flag_change")
                elif not link.running:
                    send_command(Drive0(desired.flag), now, "request_repeat")
                else:
                    send_command(desired, now, "execute")
            else:
                send_command(desired, now, "other")

            # 记录控制周期（与每帧序号/ACK/任务/时间/拒绝/输出/实测轮速）
            rec = {
                "kind": "cycle", "t": round(float(now), 4), "phase": ctrl.phase, "ctrl_reason": ctrl.reason,
                "ready": ready, "link_task": int(link.task), "link_running": bool(link.running),
                "mcu_status": int(mcu.status), "mcu_task": int(mcu.task), "mcu_flag": int(mcu.flag),
                "mcu_output": [round(x, 5) for x in mcu.last_cmd],
                "control_seq": int(mcu.ack), "mcu_status_seq": int(mcu.status_seq - 1) & 0xFFFF,
                "status_ack": int(last_report.ack) if last_report else None,
                "reject": last_reject,
                "evidence": {k: ev[k] for k in ("landed", "past_edge", "settled")},
                "wheel_speeds": [round(float(x), 4) for x in wheel_speeds],
                "status_fresh": bool(status_fresh), "action_success": bool(action_success),
                "est": [round(float(x), 4) for x in odo.xyz] if pose_source == "odometry" else None,
                "truth_x": round(float(data.xpos[base_id][0]), 4),
                "truth_z": round(float(data.xpos[base_id][2]), 4),
                "terrain_stamp": (round(float(ctrl.terrain.stamp), 3) if math.isfinite(ctrl.terrain.stamp) else None),
                "scan_age": (round(float(now - ctrl.terrain.stamp), 3) if math.isfinite(ctrl.terrain.stamp) else None),
                "scan_points": int(last_scan_count),
            }
            control_records.append(rec)
            if trace_list is not None and (control_ticks % 5 == 0 or ctrl.phase != ctrl_phase_before
                                           or not ready):
                trace_list.append({"kind": "cycle", **rec})
            if not action_task and ctrl.phase not in ("WAIT", "ALIGN"):
                action_task = int(link.task) if link.task else None
            if ctrl.phase in ("WAIT", "ALIGN"):
                action_task = None

        # ---- 物理推进：只吃 MCU 输出（绝不旁路 command）-------------
        drive(data, mcu.last_cmd, robot)
        mj.mj_step(model, data)

        if record_callback is not None and k % max(1, int(record_every)) == 0:
            record_callback({
                "k": k, "sim_t": float(now), "phase": ctrl.phase,
                "ctrl_reason": ctrl.reason, "x": float(data.xpos[base_id][0]),
                "y": float(data.xpos[base_id][1]), "z": float(data.xpos[base_id][2]), "base_z": float(data.qpos[2]),
                "est": [float(v) for v in odo.xyz],
                "speed": float(np.linalg.norm(data.qvel[:3])),
                "mcu_status": int(mcu.status), "mcu_output": tuple(float(v) for v in mcu.last_cmd),
                "mcu_ack": int(mcu.ack), "mcu_status_seq": int(mcu.status_seq),
                "ready": bool(last_ready), "action_success": bool(action_success),
                "evidence": last_ev or {}, "outcome": outcome,
                "link_task": int(link.task), "link_running": bool(link.running),
                "scan_points": int(last_scan_count), "scan_cloud": last_scan_pts,
                "clearance_m": ctrl.margin, "support_window": debug_window,
                "scan_stamp": ctrl.terrain.stamp,
                "model": model, "data": data, "final": False,
            })

        if outcome in ("DONE", "UNCONFIRMED"):
            break
        if outcome == "FAULT":
            # 故障后继续推进仿真到实际停稳，记录制动/后滑距离；不是检测到失败就冻结画面。
            if fault_settle_until is not None and now >= fault_settle_until:
                break
        if not action_success and ctrl.phase in ("DONE", "FAULT") and k > 80:
            # 让上面的状态分支在下一控制周期执行 break，不在此提前 return。
            pass

    if record_callback is not None:
        record_callback({
            "k": k, "sim_t": float(now), "phase": ctrl.phase, "ctrl_reason": ctrl.reason,
            "x": float(data.xpos[base_id][0]), "y": float(data.xpos[base_id][1]),
            "z": float(data.xpos[base_id][2]),
            "base_z": float(data.qpos[2]), "est": [float(v) for v in odo.xyz],
            "speed": float(np.linalg.norm(data.qvel[:3])),
            "mcu_status": int(mcu.status), "mcu_output": tuple(float(v) for v in mcu.last_cmd),
            "mcu_ack": int(mcu.ack), "mcu_status_seq": int(mcu.status_seq),
            "ready": bool(last_ready), "action_success": bool(action_success),
            "evidence": last_ev or {}, "outcome": outcome,
            "link_task": int(link.task), "link_running": bool(link.running),
            "scan_points": int(last_scan_count), "scan_cloud": last_scan_pts,
            "clearance_m": ctrl.margin, "support_window": debug_window,
            "scan_stamp": ctrl.terrain.stamp,
            "model": model, "data": data, "final": True,
        })

    # ---- 收尾：如果循环自然结束而尚未有结论，给明确原因 ---------------
    if outcome == "RUNNING":
        if ctrl.phase == "DONE" and action_success and mcu_idle_after_success:
            outcome = "DONE"
        else:
            outcome = "TIMEOUT"
            failure_reason = failure_reason or "max_time_reached"

    if outcome == "DONE" and not mcu_idle_after_success:
        outcome = "UNCONFIRMED"
        failure_reason = "mcu_stop_idle_not_confirmed"
    if outcome == "DONE" and discrete_used and not action_success:
        outcome = "UNCONFIRMED"
        failure_reason = "mcu_success_not_confirmed"

    truth_xyz = data.xpos[base_id].copy()
    est_xyz = odo.xyz.copy()
    result = LoopResult(
        outcome=outcome, reason=failure_reason or ctrl.reason, phase=ctrl.phase,
        x=float(truth_xyz[0]), y=float(truth_xyz[1]), z=float(truth_xyz[2]), base_z=float(data.qpos[2]),
        world=world, route_config=str(route_config) if route_config else str(CONFIG),
        truth_xyz=[float(v) for v in truth_xyz],
        estimate_xyz=[float(v) for v in est_xyz],
        estimate_error_m=float(np.linalg.norm(est_xyz - truth_xyz)),
        pose_source=pose_source, action_success=bool(action_success),
        mcu_status=int(mcu.status), mcu_task=int(mcu.task), mcu_fault=int(mcu.fault),
        mcu_status_seq=int(mcu.status_seq), last_ctrl_flag=int(ctrl.phase == "DONE" and Flag.STOP or Flag.STOP),
        max_s=float(max_s), max_truth_x=float(max_truth_x),
        fault_first_t=fault_first_t, fault_first_x=fault_first_x,
        post_fault_travel_m=(None if fault_first_s is None else float(max_fault_excursion)),
        final_speed=float(np.linalg.norm(data.qvel[:3])), final_pitch=float(math.asin(max(-1.0, min(1.0, float(data.xmat[base_id].reshape(3,3)[2,0]))))),
        mcu_events=list(mcu.events)[-400:],
        transport_stats=transport.stats.__dict__.copy(),
        link_error=link_error, last_reject=last_reject, send_reject=last_reject,
        trace=control_records if trace_list is not None else None,
        trace_len=len(control_records), elapsed_sim_s=float(mj_data_time(data)),
        scan_stamp=float(ctrl.terrain.stamp) if math.isfinite(ctrl.terrain.stamp) else None,
        report_count=len(report_by_ack),
    )
    return result


def mj_data_time(data) -> float:
    try:
        return float(data.time)
    except Exception:  # noqa: BLE001
        return 0.0


def link_flag_drive(link):
    """同号 EXECUTE 的零速 Drive（不改变 Link.task / flag）。"""
    from meic_livo.protocol import Drive
    return Drive(0.0, 0.0, Flag(link.flag))


def Drive0(flag):
    from meic_livo.protocol import Drive
    return Drive(0.0, 0.0, Flag(flag))


if __name__ == "__main__":
    import json
    r = run_integrated(seed=7, trace=[])
    print(json.dumps({k: v for k, v in r.items() if k not in ("trace", "mcu_events")}, ensure_ascii=False, indent=2))
