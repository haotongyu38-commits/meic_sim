# -*- coding: utf-8 -*-
"""上台阶规划器（meic_livo.stairs）在完整比赛场地里的 MuJoCo 测试闭环。

范围（重要）：
- 场景/车模/MID360 扫描/灯光/D455 渲染都来自 `physim.competition`（压缩包 11x11 场地
  + vehicle.js 56 色网格 BR）。
- 上台阶的 MCU 升降目前是**运动学 lift assist**（同 `meic_livo/sim/stairs_sim.py` 的
  "kinematic MCU, not a model of the lift mechanism"）：升降曲线按里程给出 base z，
  前进/转向由控制器经 Link→MEIC v2→VirtualMCU 的合法指令积分；不是刚体升降机构动力学。
  这一步先验证 stairs planner + 真场地扫描 + 协议/证据链；机构动力学仍是下一项。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import mujoco as mj
import numpy as np

try:
    from .integrated_loop import (DT, CONTROL_EVERY, SCAN_EVERY, LINK_TIMEOUT, MCU_TIMEOUT,
                                  LoopResult, _status_brief, scanner_module)
    from .paths import ROOT, ensure_meic_livo, resolve_meic_livo
    from .competition import scene, spawn_base, BASE_Z
    from .serial_sim import SimulatedTransport
    from .mcu import VirtualMCU
    from .robot_profile import load_robot_profile
    from .full_field import drive
except ImportError:  # pragma: no cover
    from integrated_loop import (DT, CONTROL_EVERY, SCAN_EVERY, LINK_TIMEOUT, MCU_TIMEOUT,
                                 LoopResult, _status_brief, scanner_module)
    from paths import ROOT, ensure_meic_livo, resolve_meic_livo
    from competition import scene, spawn_base, BASE_Z
    from serial_sim import SimulatedTransport
    from mcu import VirtualMCU
    from robot_profile import load_robot_profile
    from full_field import drive

ensure_meic_livo()
from meic_livo.stairs import Stairs, load_steps, Feedback  # noqa: E402
from meic_livo.ramp import ZERO  # noqa: E402
from meic_livo.protocol import Link, Flag, Decoder, READY, Drive  # noqa: E402
from meic_livo.calibration import wrap  # noqa: E402

_livo_root, _livo_ros = resolve_meic_livo()
CONFIG = Path(_livo_root / "ros/meic_livo/config/stairs.nuwa_v4_red_entry.yaml")


def lift_height(s, start=-0.38, step=0.30, rise=0.15, count=4):
    """Entry stairs: 4 rises of .15 m. start=.38 m before the first edge so the
    kinematic lift clears the tread before the (visual) wheels reach it."""
    return float(sum(rise * min(1.0, max(0.0, (s - start - step * i) / step)) for i in range(count)))


def _ancestors(m, b):
    out = []
    while b > 0:
        b = int(m.body_parentid[b]); out.append(b)
    return out


def run_stairs(seed=7, trace=None, *, max_time_s: float = 32.0,
               record_callback=None, record_every: int = 40,
               route_config: str = None, lift_start: float = -0.38,
               lift_capable: bool = True, physical_lift: bool = True) -> LoopResult:
    """Run the meic_livo stairs planner on the red entry stairs.

    With physical_lift=True (default) the old direct qpos[2] write is NOT used:
    a vertical force actuator (active stair-lift jack, force-limited PD) lifts the
    free base and MuJoCo integrates qpos[2]/qvel[2]; x/y/yaw still follow the
    STAIRS controller's command integration (same as before).  The MCU STAIRS
    authorization gates the lift force.  The retractable stair rollers remain in
    the model as a simple auxiliary kit (currently retracted, not load-bearing).
    physical_lift=False keeps the old kinematic lift for A/B comparison.

    Returns LoopResult with outcome in {DONE, FAULT, UNCONFIRMED, TIMEOUT}; a DONE means
    the planner completed its own WAIT→ALIGN→APPROACH→REQUEST→CROSS→SETTLE→DONE sequence,
    VirtualMCU got landed/past_edge/settled evidence and Link accepted SUCCEEDED then STOP/IDLE.
    """
    robot = load_robot_profile()
    route = load_steps(Path(route_config) if route_config else CONFIG, "entry", training=True)
    ctrl = Stairs(route)
    rng = np.random.default_rng(seed)

    # initial kinematic state in route coordinates
    s, y, yaw_rel = -float(route.staging), 0.0, 0.0
    lift = lift_height(s, lift_start)
    heading = float(route.heading)

    def world_xy(sv, yv):
        xy = route.origin[:2] + route.axes.T @ np.array([sv, yv])
        return float(xy[0]), float(xy[1])

    sx, sy = world_xy(s, y)
    model = mj.MjModel.from_xml_string(scene(robot, None, spawn=(sx, sy, heading)))
    data = mj.MjData(model)
    base_id = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, "base")
    # mass of the base subtree (used only by the force-driven stair-lift actuator)
    robot_mass = float(sum(model.body_mass[i] for i in range(model.nbody)
                           if i == base_id or base_id in _ancestors(model, i)))
    spawn_base(data, sx, sy, float(route.origin[2]) + float(robot.base_z), heading)
    data.time = 0.0
    mj.mj_forward(model, data)

    extrinsics = __import__("physim.sensor_extrinsics", fromlist=["load_sensor_extrinsics"]).load_sensor_extrinsics()
    scan_origin = tuple(float(v) for v in extrinsics["frames"]["mid360_link"]["xyz_m"])
    scanner = scanner_module().Scanner(rng, False, origin=scan_origin, body_id=base_id,
                                            elevation=(-70.0, 15.0), density=(188, 76))
    case_up = scanner_module().Case("up")

    transport = SimulatedTransport(down_latency=0.006, up_latency=0.006)
    link = Link(timeout=LINK_TIMEOUT)
    mcu = VirtualMCU(sim_cmd_sink=None, lift_up=lift_capable, lift_down=lift_capable, tool=True, timeout_s=MCU_TIMEOUT)
    decoder = Decoder()

    def set_base_pose(now):
        psi = heading + yaw_rel
        wx, wy = world_xy(s, y)
        wz = float(route.origin[2]) + float(robot.base_z) + lift
        if physical_lift:
            # x/y/yaw still follow the STAIRS planner's command integration; the
            # vertical DOF is left to the MuJoCo stair-lift force actuator below.
            data.qpos[0:2] = [wx, wy]
            data.qpos[3:7] = [math.cos(psi / 2), 0.0, 0.0, math.sin(psi / 2)]
            data.qvel[0:2] = 0.0
            data.qvel[3:6] = 0.0
        else:
            data.qpos[0:3] = [wx, wy, wz]
            data.qpos[3:7] = [math.cos(psi / 2), 0.0, 0.0, math.sin(psi / 2)]
        data.time = max(0.0, now - 1.0)

    def update_wheel_visuals():
        # wheel steer to ctrl target, spin by ctrl wheel angular velocity
        for i in range(4):
            sv = data.qpos[7 + 2 * i]
            tv = data.ctrl[2 * i]
            data.qpos[7 + 2 * i] = sv + wrap(tv - sv)  # settle at target (instant for visual)
            data.qpos[8 + 2 * i] += float(data.ctrl[2 * i + 1]) * DT

    trace_list = trace if isinstance(trace, list) else None
    control_records = []
    last_report = None
    last_report_at = None
    last_status_decode_at = None
    last_ev = None
    last_ready = False
    last_scan_count = 0
    last_scan_pts = None
    stable_since = None
    last_reason = ""
    link_error = None
    last_reject = None
    action_success = False
    success_ack_at = None
    stop_after_success_sent = False
    mcu_idle_after_success = False
    outcome = "RUNNING"
    failure_reason = ""
    max_s = float(s)
    controller_done_at = None
    crash = None
    last_pose = None
    lift_authorized = False
    prev_target_z = None
    lift_err_max = 0.0
    lift_err_sq = 0.0
    lift_err_n = 0
    lift_force_peak = 0.0

    def send_command(cmd, now, note=""):
        nonlocal last_reject
        try:
            frame = link.issue(cmd, now)
        except ValueError as exc:  # noqa: PERF203
            last_reject = f"{type(exc).__name__}: {exc}"
            return False
        transport.host_send(frame, now)
        if trace_list is not None:
            trace_list.append({"kind": "control", "t": round(float(now), 5), "note": note,
                               "seq": (link.seq - 1) & 0xFFFF, "flag": int(cmd.flag),
                               "vx": float(cmd.vx), "vy": float(cmd.vy), "task": int(link.task),
                               "running": bool(link.running)})
        return True

    loop_steps = int(round(max_time_s / DT))
    k = 0
    for k in range(loop_steps):
        t = k * DT
        now = 1.0 + t
        if crash:
            break

        # ---- MEIC v2 bytes in flight / MCU state machine ----------------
        for raw in transport.deliver_down(now):
            for frame in mcu.feed(raw, now):
                transport.mcu_send([frame], now)
        for frame in mcu.tick(now):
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
                    if int(rep.status) == 2 and rep.task and rep.echo:
                        action_success = True
                        success_ack_at = now
                    if stop_after_success_sent and int(rep.status) == 0 and int(rep.task) == 0:
                        mcu_idle_after_success = True

        if k % CONTROL_EVERY == 0:
            control_ticks = k // CONTROL_EVERY
            # apply the current kinematic pose to MuJoCo, then ray-scan the REAL stairs
            set_base_pose(now)
            mj.mj_forward(model, data)
            if k % SCAN_EVERY == 0:
                pts = scanner.scan(model, data, case_up)
                last_scan_count = int(len(pts))
                last_scan_pts = pts
                ctrl.terrain.observe(now, pts)
            rot = data.xmat[base_id].reshape(3, 3)
            last_pose = route.pose(now, data.xpos[base_id].copy(), rot)

            status_fresh = last_status_decode_at is not None and now - last_status_decode_at <= LINK_TIMEOUT + 1e-9
            report_fresh = last_report_at is not None and now - last_report_at <= LINK_TIMEOUT + 1e-9
            ready = bool(status_fresh and report_fresh and last_report is not None
                         and (last_report.bits & READY) and last_report.healthy
                         and not mcu.lost and mcu.fault == 0)
            fb = (Feedback(float(last_report_at), int(last_report.status), int(last_report.echo))
                  if last_report is not None and report_fresh else None)

            desired = ctrl.tick(now, last_pose, fb, ready)
            last_reason = ctrl.reason

            # kinematic evidence for VirtualMCU success (same contract as ramp)
            floor = float(lift)
            landed = abs(floor - float(route.goal_z)) <= 0.04 and abs(y) <= 0.04
            past_edge = s >= float(route.run) + 0.12
            speed_kin = float(math.hypot(*mcu.last_cmd[:2]))
            stable_now = bool(landed and past_edge and speed_kin <= 0.05 and abs(y) <= 0.04)
            if stable_now:
                stable_since = stable_since if stable_since is not None else now
            else:
                stable_since = None
            settled = stable_since is not None and now - stable_since >= 0.20
            ev = {"landed": bool(landed), "past_edge": bool(past_edge), "settled": bool(settled),
                  "s": float(s), "y": float(y), "lift": float(lift), "speed": speed_kin,
                  "stable_since": stable_since}
            stable_since = ev.pop("stable_since")
            if (not action_success and mcu.status == 1 and mcu.executing and mcu.task
                    and last_report is not None and last_report.healthy):
                mcu.confirm(now, mcu.task, mcu.flag, ev)
            last_ev = dict(ev)
            last_ready = bool(ready)
            max_s = max(max_s, float(s))

            # ---- command conversion: body command -> legal MEIC v2 sequence ----
            if ctrl.phase == "FAULT":
                outcome = "FAULT"
                failure_reason = ctrl.reason or "controller_fault"
                send_command(ZERO, now, "stop_after_fault")
            elif action_success:
                if not stop_after_success_sent:
                    send_command(ZERO, now, "stop_after_success")
                    stop_after_success_sent = True
                else:
                    send_command(ZERO, now, "stop_heartbeat")
                if ctrl.phase == "DONE" and mcu_idle_after_success:
                    outcome = "DONE"
            elif not ready:
                send_command(ZERO, now, "stop_handshake" if ctrl.phase in ("WAIT", "ALIGN") else "stop_link_lost")
            elif desired.flag in (Flag.DRIVE, Flag.TURN_LEFT, Flag.TURN_RIGHT):
                if link.task:
                    send_command(ZERO, now, "stop_before_ground_drive")
                else:
                    send_command(desired, now, "drive")
            elif desired.flag == Flag.STOP:
                if link.task and link.running:
                    from meic_livo.protocol import Drive as _D
                    send_command(_D(0.0, 0.0, Flag(link.flag)), now, "execute_zero_same_task")
                else:
                    send_command(ZERO, now, "zero_idle")
            elif desired.flag in (Flag.STAIRS, Flag.LEDGE, Flag.STAIRS_DOWN, Flag.LEDGE_DOWN):
                if link.task == 0:
                    send_command(Drive(0.0, 0.0, desired.flag), now, "request_zero")
                elif link.flag != int(desired.flag):
                    send_command(ZERO, now, "stop_flag_change")
                elif not link.running:
                    send_command(Drive(0.0, 0.0, desired.flag), now, "request_repeat")
                else:
                    send_command(desired, now, "execute")
            else:
                send_command(desired, now, "other")

            rec = {"kind": "cycle", "t": round(float(now), 4), "phase": ctrl.phase,
                   "ctrl_reason": ctrl.reason, "ready": ready,
                   "link_task": int(link.task), "link_running": bool(link.running),
                   "mcu_status": int(mcu.status), "mcu_task": int(mcu.task), "mcu_flag": int(mcu.flag),
                   "mcu_ack": int(mcu.ack), "mcu_output": [round(float(x), 5) for x in mcu.last_cmd],
                   "action_success": bool(action_success), "evidence": dict(ev),
                   "s": round(float(s), 4), "y": round(float(y), 4),
                   "yaw_rel": round(float(yaw_rel), 4), "lift": round(float(lift), 4),
                   "physical_lift": bool(physical_lift),
                   "stair_lift_force": round(float(data.qfrc_applied[2]), 2),
                   "x": round(float(data.xpos[base_id][0]), 4),
                   "y_world": round(float(data.xpos[base_id][1]), 4),
                   "z": round(float(data.xpos[base_id][2]), 4),
                   "scan_points": int(last_scan_count), "reject": last_reject}
            control_records.append(rec)
            if trace_list is not None and (control_ticks % 5 == 0 or ctrl.phase != "WAIT" and control_ticks % 5 == 0
                                           or not ready):
                trace_list.append(rec)

            drive(data, mcu.last_cmd, robot)
            if not physical_lift:
                update_wheel_visuals()

            if record_callback is not None and k % max(1, int(record_every)) == 0:
                record_callback({
                    "k": k, "sim_t": float(now), "phase": ctrl.phase, "ctrl_reason": ctrl.reason,
                    "x": float(data.xpos[base_id][0]), "y": float(data.xpos[base_id][1]),
                    "z": float(data.xpos[base_id][2]), "base_z": float(data.qpos[2]),
                    "s": float(s), "lift": float(lift), "y_rel": float(y),
                    "est": [float(data.xpos[base_id][0]), float(data.xpos[base_id][1]), float(data.xpos[base_id][2])],
                    "speed": speed_kin,
                    "mcu_status": int(mcu.status), "mcu_output": tuple(float(v) for v in mcu.last_cmd),
                    "mcu_ack": int(mcu.ack), "mcu_status_seq": int(mcu.status_seq),
                    "ready": bool(ready), "action_success": bool(action_success),
                    "evidence": dict(ev), "outcome": outcome,
                    "link_task": int(link.task), "link_running": bool(link.running),
                    "scan_points": int(last_scan_count), "scan_cloud": last_scan_pts,
                    "physical_lift": bool(physical_lift),
                    "stair_lift_force": float(data.qfrc_applied[2]),
                    "model": model, "data": data, "final": False,
                })

        # ---- kinematic integration (commands already passed the protocol) ---
        vx, vy, wz = mcu.last_cmd
        ds = (vx * math.cos(yaw_rel) - vy * math.sin(yaw_rel)) * DT
        dy = (vx * math.sin(yaw_rel) + vy * math.cos(yaw_rel)) * DT
        s += ds
        y += dy
        yaw_rel += wz * DT
        # MCU 互锁：只有 STAIRS 任务被 VirtualMCU 接受进入 RUNNING（能力/握手/许可）
        # 后才允许真实抬升；一旦授权即保持到下车。未授权时 base 高度保持 0 抬升。
        if mcu.status == 1 and int(mcu.flag) == int(Flag.STAIRS):
            lift_authorized = True
        lift = lift_height(s, lift_start) if lift_authorized else 0.0
        if physical_lift:
            target_z = float(route.origin[2]) + float(robot.base_z) + lift
            if prev_target_z is None:
                prev_target_z = target_z
            vz_cmd = (target_z - prev_target_z) / DT
            prev_target_z = target_z
            # vertical jack / active suspension; do not snap qpos[2].
            # feed-forward target vz + critically damped PD around target height.
            fz = (robot_mass * 9.81 + 400000.0 * (target_z - float(data.qpos[2]))
                  + 10000.0 * (vz_cmd - float(data.qvel[2])))
            data.qfrc_applied[2] = max(-20000.0, min(20000.0, fz))
            mj.mj_step(model, data)
            err = float(data.qpos[2]) - target_z
            lift_err_max = max(lift_err_max, abs(err))
            lift_err_sq += err * err
            lift_err_n += 1
            lift_force_peak = max(lift_force_peak, abs(float(data.qfrc_applied[2])))

        if outcome in ("DONE", "UNCONFIRMED"):
            break

    # end-of-loop bookkeeping
    if outcome == "RUNNING":
        outcome = "TIMEOUT"
        failure_reason = failure_reason or "max_time_reached"
    if outcome == "DONE" and not mcu_idle_after_success:
        outcome = "UNCONFIRMED"
        failure_reason = "mcu_stop_idle_not_confirmed"
    if outcome == "DONE" and not action_success:
        outcome = "UNCONFIRMED"
        failure_reason = "mcu_success_not_confirmed"

    # The stair planner is kinematic, so its final pose can sit ~1 mm above the
    # landing.  Let MuJoCo resolve real wheel/platform contacts for a short
    # post-DONE settle (all controls zero) so the car visually rests on L1.
    data.qfrc_applied[:] = 0.0
    if outcome == "DONE":
        data.ctrl[:] = 0.0
        mj.mj_step(model, data, nstep=80)

    if record_callback is not None:
        record_callback({
            "k": k, "sim_t": float(1.0 + k * DT), "phase": ctrl.phase, "ctrl_reason": ctrl.reason,
            "x": float(data.xpos[base_id][0]), "y": float(data.xpos[base_id][1]),
            "z": float(data.xpos[base_id][2]), "base_z": float(data.qpos[2]),
            "s": float(s), "lift": float(lift), "y_rel": float(y),
            "est": [float(v) for v in data.xpos[base_id]],
            "speed": float(math.hypot(*mcu.last_cmd[:2])),
            "mcu_status": int(mcu.status), "mcu_output": tuple(float(v) for v in mcu.last_cmd),
            "mcu_ack": int(mcu.ack), "mcu_status_seq": int(mcu.status_seq),
            "ready": last_ready, "action_success": bool(action_success),
            "evidence": last_ev or {}, "outcome": outcome,
            "link_task": int(link.task), "link_running": bool(link.running),
            "scan_points": int(last_scan_count), "scan_cloud": last_scan_pts,
            "physical_lift": bool(physical_lift),
            "stair_lift_force": float(data.qfrc_applied[2]),
            "model": model, "data": data, "final": True,
        })

    return LoopResult(
        outcome=outcome, reason=failure_reason or last_reason, phase=ctrl.phase,
        x=float(data.xpos[base_id][0]), y=float(data.xpos[base_id][1]), z=float(data.xpos[base_id][2]),
        base_z=float(data.qpos[2]), max_s=float(max_s), s=float(s), lift=float(lift), y_rel=float(y),
        estimate_error_m=float("nan"),
        pose_source=("mujoco_stairs_force_lift" if physical_lift else "kinematic_stairs_lift"),
        action_success=bool(action_success), mcu_status=int(mcu.status), mcu_task=int(mcu.task),
        mcu_fault=int(mcu.fault), mcu_status_seq=int(mcu.status_seq),
        trace=control_records if trace_list is not None else None, trace_len=len(control_records),
        scan_stamp=(float(ctrl.terrain.stamp) if math.isfinite(ctrl.terrain.stamp) else None),
        mcu_events=list(mcu.events)[-400:], transport_stats=transport.stats.__dict__.copy(),
        link_error=link_error, last_reject=last_reject,
        scan_points=int(last_scan_count),
        lift_mode=("force_driven_vertical_stair_lift_xy_planner" if physical_lift
                   else "kinematic_mcu_assist_not_rigid_lift"),
        lift_authorized=bool(lift_authorized), lift_capable=bool(lift_capable),
        physical_lift=bool(physical_lift),
        lift_tracking_max_m=round(lift_err_max, 6),
        lift_tracking_rms_m=round(math.sqrt(lift_err_sq / max(1, lift_err_n)), 6),
        lift_force_peak_n=round(lift_force_peak, 2),
        world="competition", route_config=str(route_config or CONFIG),
    )
