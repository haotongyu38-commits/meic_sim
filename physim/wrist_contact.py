"""Friction-grip and wrist actuator exercises for the BR."""

import math
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .br_mechanisms import WRIST_LIMIT_RAD
from .competition import DT, scene


def actuator_id(model, joint_name):
    joint = model.joint(joint_name).id
    return next(i for i in range(model.nu) if int(model.actuator_trnid[i, 0]) == joint)


def held_body(model, data):
    """Require both jaw pads to load the same movable body."""
    loads = []
    force = np.empty(6)
    for side in ("left", "right"):
        jaw = model.geom(f"jaw_{side}_collision").id
        seen = set()
        for i, contact in enumerate(data.contact):
            g1, g2 = int(contact.geom1), int(contact.geom2)
            if jaw not in (g1, g2):
                continue
            other = g2 if g1 == jaw else g1
            body = int(model.geom_bodyid[other])
            jadr = int(model.body_jntadr[body])
            if model.body_jntnum[body] != 1 or model.jnt_type[jadr] != mj.mjtJoint.mjJNT_FREE:
                continue
            mj.mj_contactForce(model, data, i, force)
            if force[0] > 2.0:
                seen.add(body)
        loads.append(seen)
    ids = loads[0] & loads[1]
    return ids.pop() if len(ids) == 1 else None


def execute_wrist_flip(model, data, *, grip_lift, grip_reach, observer=None):
    """Rotate a contacted cap with the wrist servo. Fail if it leaves the pads."""
    targets = {name: actuator_id(model, name) for name in
               ("lift_joint", "reach_joint", "wrist_joint", "jaw_left_joint", "jaw_right_joint")}
    stages = []
    target_id = None

    def step(stage, seconds):
        held_frames = 0
        for k in range(round(seconds / DT)):
            mj.mj_step(model, data)
            if k % 8:
                continue
            if target_id is not None and held_body(model, data) == target_id:
                held_frames += 1
            if observer is not None:
                observer(model, data, stage)
        stages.append({"stage": stage, "holding_samples": held_frames, "time_s": float(data.time)})
        return held_frames

    def result(reason, **extra):
        return {"success": not reason, "reason": reason, "stages": stages, **extra}

    lift, reach, wrist = (targets[k] for k in ("lift_joint", "reach_joint", "wrist_joint"))
    jaws = [targets[k] for k in ("jaw_left_joint", "jaw_right_joint")]
    for joint, value in (("lift_joint", grip_lift), ("reach_joint", grip_reach)):
        info = model.joint(joint)
        lo, hi = info.range
        if not lo <= value <= hi:
            return result(f"{joint}_outside_range")
    if grip_lift + .25 > model.joint("lift_joint").range[1]:
        return result("insufficient_wrist_clearance")

    data.ctrl[jaws] = .072
    data.ctrl[wrist] = 0.
    data.ctrl[lift] = grip_lift
    data.ctrl[reach] = grip_reach
    step("align_open", .75)
    data.ctrl[jaws] = -.11
    step("close", .55)
    target_id = held_body(model, data)
    if target_id is None:
        return result("no_bilateral_contact")
    z0 = float(data.xpos[target_id, 2])
    rzz_start = float(data.xmat[target_id, 8])
    data.ctrl[lift] = grip_lift + .25
    step("lift", .72)
    if held_body(model, data) != target_id or data.xpos[target_id, 2] - z0 < .18:
        return result("lost_contact_during_lift")
    for goal in np.linspace(0., WRIST_LIMIT_RAD, 13)[1:]:
        data.ctrl[wrist] = goal
        step("roll", .13)
        if held_body(model, data) != target_id:
            return result("lost_contact_during_roll")
    step("settle_roll", .24)
    rzz_rotated = float(data.xmat[target_id, 8])
    if held_body(model, data) != target_id or rzz_start * rzz_rotated > -.65:
        return result("object_rotation_unconfirmed")
    data.ctrl[lift] = grip_lift
    step("lower", .78)
    data.ctrl[jaws] = .072
    step("release", .55)
    data.ctrl[lift] = grip_lift + .16
    step("clear", .75)
    rzz_final = float(data.xmat[target_id, 8])
    put_down = (held_body(model, data) != target_id and rzz_start * rzz_final < -.65
                and abs(float(data.xpos[target_id, 2]) - z0) < .045
                and np.linalg.norm(data.cvel[target_id, 3:]) < .035)
    return result("" if put_down else "placement_unconfirmed",
                  object_name=model.body(target_id).name, rzz_start=rzz_start,
                  rzz_rotated=rzz_rotated, rzz_final=rzz_final)


def run_wrist_fixture(observer=None):
    """Bench with a 200 mm cap on a fixed support and the BR's real jaw pads."""
    x, y = -4.50, -4.10
    root = ET.fromstring(scene(spawn=(x, y, 0.), all_vehicles=False, with_props=False, visuals=False))
    world = root.find("worldbody")
    world.append(ET.fromstring(f"""
        <geom name="fixture_shelf" type="box" pos="{x+.52} {y} .285"
              size=".12 .105 .030" rgba=".45 .45 .45 1"/>
    """))
    world.append(ET.fromstring(f"""
        <body name="fixture_cap" pos="{x+.52} {y} .4155">
          <freejoint/>
          <geom type="box" size=".10 .10 .10" mass=".10" friction=".7 .005 .0001" rgba=".2 .3 .8 1"/>
          <geom type="box" size=".101 .101 .001" pos="0 0 .101"
                contype="0" conaffinity="0" mass="0" rgba=".9 .2 .2 1"/>
        </body>
    """))
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    return execute_wrist_flip(model, data, grip_lift=0., grip_reach=.35, observer=observer)
