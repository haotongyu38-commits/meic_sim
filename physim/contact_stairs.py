"""Contact-driven stair mechanism bench using the web_v4 field collision model.

The bench observes simulator position and contacts as instrumentation. It
exercises the mechanism and records evidence. It is independent of the
sensor-driven route planner and never sets base state after the initial spawn.
"""

from dataclasses import dataclass
import math
from pathlib import Path

import mujoco as mj
import numpy as np

from . import br_mechanisms as mech
from .competition import DT, load_scene_model, spawn_base
from .full_field import drive
from .mcu import VirtualMCU
from .paths import ensure_meic_livo
from .robot_profile import load_robot_profile


@dataclass(frozen=True)
class Course:
    x: float
    first_edge_y: float
    low_z: float
    risers: tuple


STAIRS = Path(__file__).resolve().parents[1] / "meic_livo/ros/meic_livo/config/stairs.nuwa_v4_red_entry.yaml"
MAIN = tuple(f"main_tire{i}" for i in range(4))
AUX = ("climb_left_tire", "climb_right_tire")


def wheel_support(model, data, wheel_ids):
    """Normal loads and world contact heights for wheel-to-tread contacts."""
    load = np.zeros(len(wheel_ids))
    z_sum = np.zeros(len(wheel_ids))
    index = {int(g): i for i, g in enumerate(wheel_ids)}
    force = np.empty(6)
    for k in range(data.ncon):
        c = data.contact[k]
        g1, g2 = int(c.geom1), int(c.geom2)
        if abs(c.frame[2]) < .7:
            continue
        wheel, surface = (g1, g2) if g1 in index else (g2, g1)
        if wheel not in index or model.geom_group[surface] != 3:
            continue
        mj.mj_contactForce(model, data, k, force)
        normal = max(0., float(force[0])) * abs(float(c.frame[2]))
        i = index[wheel]
        load[i] += normal
        z_sum[i] += normal * float(c.pos[2])
    height = np.divide(z_sum, load, out=np.full(len(load), np.nan), where=load > 0)
    return load, height


def run_contact_stairs(section="entry", *, max_time_s=35., observer=None, lift_capable=True):
    """Attempt an ascent with position servos and tire traction only."""
    ensure_meic_livo()
    from meic_livo.protocol import Decoder, Drive, Flag, Link, RUNNING, SUCCEEDED, IDLE
    from meic_livo.stairs import load_steps

    route = load_steps(STAIRS, section, training=True)
    if not math.isclose(route.heading, math.pi/2):
        raise ValueError("contact bench expects the web_v4 red lanes along +Y")
    x, y, low_z = (float(v) for v in route.origin)
    course = Course(x, y, low_z, tuple((float(s), low_z + float(z)) for s, z in route.surfaces))
    profile = load_robot_profile()
    model = load_scene_model(profile, spawn=(course.x, course.first_edge_y - .43, math.pi / 2),
                             all_vehicles=False, with_props=False, visuals=False)
    data = mj.MjData(model)
    spawn_base(data, course.x, course.first_edge_y - .43, course.low_z + profile.base_z, math.pi / 2)
    base = model.body("base").id
    for i in range(model.nbody):
        model.body_gravcomp[i] = 0.0
    ids = [model.geom(name).id for name in (*MAIN, *AUX)]
    slide_joints = [model.joint(f"climb_{side}_joint").id for side in ("left", "right")]
    slides = [next(i for i in range(model.nu) if model.actuator_trnid[i, 0] == joint)
              for joint in slide_joints]
    motors = [next(i for i in range(model.nu) if model.actuator_trnid[i, 0] == model.joint(
        f"climb_{side}_wheel_joint").id) for side in ("left", "right")]
    step = 0
    phase = "STAGE"
    phase_t = 0.
    settled_since = None
    target_slide = 0.
    log = []
    outcome, reason = "TIMEOUT", "time_limit"
    verified = []
    entered = False
    link, mcu, decoder = Link(.15), VirtualMCU(lift_up=lift_capable), Decoder()
    flag = Flag.STAIRS if section == "entry" else Flag.LEDGE

    def exchange(drive_command, now):
        for frame in mcu.feed(link.issue(drive_command, now), now):
            for _, seq, values in decoder.feed(frame):
                report = link.accept(seq, values, now)
                if report is not None:
                    return report
        return None

    for k in range(max(1, int(max_time_s / DT))):
        mj.mj_step(model, data)
        if k % 8 != 0:
            continue
        now = float(data.time)
        p = data.xpos[base].copy()
        rot = data.xmat[base].reshape(3, 3)
        pitch = math.asin(float(np.clip(rot[2, 0], -1., 1.)))
        roll = math.asin(float(np.clip(rot[2, 1], -1., 1.)))
        heading_error = math.atan2(-rot[0, 0], rot[1, 0])
        load, contact_z = wheel_support(model, data, ids)
        s = float(p[1]) - course.first_edge_y
        edge_s, top = course.risers[step]
        front_z = min(float(data.geom_xpos[g, 2]) for g in ids[:2]) - profile.wheel_radius
        rear_z = min(float(data.geom_xpos[g, 2]) for g in ids[2:4]) - profile.wheel_radius
        supported = load > 5.
        front_top = bool(np.all(supported[:2] & (contact_z[:2] >= top - .022)))
        rear_top = bool(np.all(supported[2:4] & (contact_z[2:4] >= top - .022)))
        four = bool(np.all(supported[:4]))
        velocity = 0.
        next_phase = phase
        if phase == "STAGE":
            if now < .3:
                exchange(Drive(), now)
            else:
                report = exchange(Drive(flag=flag), now)
                if report is not None and report.status == RUNNING and link.running:
                    next_phase = "LIFT_FRONT"
                else:
                    outcome, reason = "FAULT", "lift_request_rejected"
        elif phase == "LIFT_FRONT":
            target_slide = min(mech.SCREW_TRAVEL_M, target_slide + .003)
            if front_z > top + .012 and np.all(supported[4:]) and np.any(supported[:4]):
                next_phase = "ADVANCE_FRONT"
        elif phase == "ADVANCE_FRONT":
            velocity = .075
            if min(data.geom_xpos[g, 1] for g in ids[:2]) > course.first_edge_y + edge_s + .028:
                next_phase = "LAND_FRONT"
        elif phase == "LAND_FRONT":
            target_slide = max(0., target_slide - .003)
            if front_top and four:
                next_phase = "ADVANCE_CENTER"
        elif phase == "ADVANCE_CENTER":
            target_slide = max(0., target_slide - .003)
            velocity = .070
            if s > edge_s + .055:
                next_phase = "LIFT_REAR"
        elif phase == "LIFT_REAR":
            target_slide = min(mech.SCREW_TRAVEL_M, target_slide + .003)
            if rear_z > top + .012 and np.all(supported[4:]) and np.any(supported[:4]):
                next_phase = "ADVANCE_REAR"
        elif phase == "ADVANCE_REAR":
            velocity = .075
            if min(data.geom_xpos[g, 1] for g in ids[2:4]) > course.first_edge_y + edge_s + .025:
                next_phase = "LAND_REAR"
        elif phase == "LAND_REAR":
            target_slide = max(0., target_slide - .003)
            landed = front_top and rear_top and four and np.max(load[4:]) < 5.
            stable = landed and float(np.linalg.norm(data.qvel[:3])) < .045
            settled_since = (settled_since if settled_since is not None else now) if stable else None
            if settled_since is not None and now - settled_since >= .25:
                verified.append({"step": step + 1, "t": now, "height_m": top,
                                 "main_load_n": load[:4].round(2).tolist(),
                                 "main_contact_z_m": contact_z[:4].round(4).tolist()})
                if step + 1 == len(course.risers):
                    evidence = {"landed": True, "past_edge": True, "settled": True}
                    if mcu.confirm(now, link.task, flag, evidence):
                        completed = exchange(Drive(flag=flag), now)
                        stopped = exchange(Drive(), now)
                        if completed is not None and completed.status == SUCCEEDED and stopped is not None and stopped.status == IDLE:
                            outcome, reason = "DONE", ""
                        else:
                            outcome, reason = "FAULT", "completion_unconfirmed"
                    else:
                        outcome, reason = "FAULT", "completion_rejected"
                else:
                    step += 1
                    next_phase = "LIFT_FRONT"
                    settled_since = None
        if next_phase != phase:
            phase, phase_t = next_phase, now
        entered |= bool(np.any(load[4:] > 5.))
        if abs(p[0] - course.x) > .12 or abs(heading_error) > .23 or abs(roll) > .18 or abs(pitch) > .50:
            outcome, reason = "FAULT", "stability_limit"
        if outcome == "TIMEOUT" and now - phase_t > 6.:
            outcome, reason = "FAULT", f"{phase.lower()}_unconfirmed"
        if outcome == "TIMEOUT" and phase != "STAGE":
            exchange(Drive(velocity, 0., flag), now)
            if not mcu.executing:
                outcome, reason = "FAULT", "lift_execute_rejected"
        if outcome != "TIMEOUT":
            exchange(Drive(), now)
        velocity = mcu.last_cmd[0]
        drive(data, (velocity, 0., 0.), profile)
        data.ctrl[slides] = target_slide
        data.ctrl[motors] = velocity / mech.AUX_WHEEL_RADIUS_M if target_slide > .2 else 0.
        frame = {"t": round(now, 4), "step": step + 1, "phase": phase, "base_xyz": p.round(5).tolist(),
                 "pitch_rad": round(pitch, 4), "roll_rad": round(roll, 4), "wheel_load_n": load.round(2).tolist(),
                 "contact_z_m": [round(float(z), 4) if math.isfinite(z) else None for z in contact_z],
                 "slide_m": [round(float(data.qpos[model.jnt_qposadr[j]]), 4) for j in slide_joints],
                 "slide_target_m": round(target_slide, 4), "vx_m_s": velocity,
                 "mcu_status": mcu.status, "mcu_executing": mcu.executing,
                 "outcome": outcome if outcome != "TIMEOUT" else "RUNNING",
                 "reason": reason if outcome != "TIMEOUT" else ""}
        log.append(frame)
        if observer is not None:
            observer(model, data, frame)
        if outcome != "TIMEOUT":
            break
    return {"section": section, "source": "mujoco_contact_mechanism_bench", "outcome": outcome, "phase": phase,
            "reason": reason, "aux_contact_seen": entered, "steps_verified": verified,
            "steps_required": len(course.risers), "trace": log}
