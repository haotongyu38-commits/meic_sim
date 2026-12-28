# -*- coding: utf-8 -*-
"""MuJoCo 机构任务：红方 BR 从储存区抓取积木 → 抬升 → 放到蓝方 1 层塔上 → 释放 → V4 塔分。

范围（scripted）：用 weld 做抓取/释放、真实 lift/reach/jaw 位置伺服、真实刚体碰撞；
为隔离机构动力学，base 位姿在塔间由脚本摆好（没有在这里实现平层自主导航）。
积分只计算 V4 的塔体放置分（10/20/40 × level；不含 transport/五色石/保护法则加分）。
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

try:
    from .competition import load_scene_model
    from .props import prop_layout, SNAPSHOT
except ImportError:  # pragma: no cover
    from competition import load_scene_model
    from props import prop_layout, SNAPSHOT


def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1*w2-x1*x2-y1*y2-z1*z2, w1*x2+x1*w2+y1*z2-z1*y2,
                     w1*y2-x1*z2+y1*w2+z1*x2, w1*z2+x1*y2-y1*x2+z1*w2])


def _qconj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def _aid(m, jn):
    jid = m.joint(jn).id
    return next(i for i in range(m.nu) if int(m.actuator_trnid[i, 0]) == jid)


def _side_of(name):
    # prop_tower_8_1_red / prop_red_block_00 / ...
    if '_red' in name:
        return 'red'
    if '_blue' in name:
        return 'blue'
    return None


def tower_points(m, d):
    """Read actual block/cap bodies by position; return V4 tower placement points only."""
    snap = json.loads(SNAPSHOT.read_text())
    centers = [(float(t['x']), -float(t['z']), int(t['level'])) for t in snap['towers']]
    layouts = prop_layout()
    kinds = {p['name']: p['kind'] for p in layouts if p['kind'] in ('block', 'cap')}
    layers = {i: {} for i in range(len(centers))}
    for name, kind in kinds.items():
        bid = __import__('mujoco').mj_name2id(m, __import__('mujoco').mjtObj.mjOBJ_BODY, name)
        if bid < 0:
            continue
        x, y, z = d.xpos[bid]
        for i, (cx, cy, level) in enumerate(centers):
            if abs(x-cx) <= .24 and abs(y-cy) <= .24:
                base = .9 if level == 2 else .6
                rel = z - base
                layer = min(range(3), key=lambda k: abs(rel - [.175, .525, .8][k]))
                side = _side_of(name)
                if side and abs(rel - [.175, .525, .8][layer]) <= .12:
                    layers[i][layer] = side
                break
    pts = {'red': 0, 'blue': 0}
    full = {'red': 0, 'blue': 0}
    for i, (_, _, level) in enumerate(centers):
        for layer, side in layers[i].items():
            pts[side] += (10 << layer) * level
            if layer == 2:
                full[side] += 1
    return {'points': pts, 'full': full, 'layers': {str(k): v for k, v in layers.items()}}


def run_grasp_place(seed=7):
    """Pick stock red block -> lift -> place on tower7 (blue L1, 1 block) -> release.

    Returns evidence dict incl. positions before/after, weld status, tower points.
    """
    m = load_scene_model()
    d = __import__('mujoco').MjData(m)
    __import__('mujoco').mj_forward(m, d)
    blk = 'prop_red_block_00'
    bid = __import__('mujoco').mj_name2id(m, __import__('mujoco').mjtObj.mjOBJ_BODY, blk)
    rid = __import__('mujoco').mj_name2id(m, __import__('mujoco').mjtObj.mjOBJ_BODY, 'reach_link')
    eqid = __import__('mujoco').mj_name2id(m, __import__('mujoco').mjtObj.mjOBJ_EQUALITY, 'grasp_' + blk)
    before = tower_points(m, d)
    b0 = d.xpos[bid].copy()
    events = []
    # 1) approach the red stock block from the east, at floor level, lift down; jaws open.
    yaw = math.pi
    qts = {'lift_joint': -.171, 'reach_joint': .35, 'jaw_left_joint': .05, 'jaw_right_joint': .05}
    d.qpos[:7] = [b0[0] + .52, b0[1], .121, math.cos(yaw/2), 0, 0, math.sin(yaw/2)]
    d.qvel[:] = 0
    for jn, v in qts.items():
        d.qpos[int(m.joint(jn).qposadr[0])] = v
        d.ctrl[_aid(m, jn)] = v
    __import__('mujoco').mj_forward(m, d)
    __import__('mujoco').mj_step(m, d, nstep=40)
    events.append({'step': 'approach', 'block': d.xpos[bid].tolist()})
    # 2) close jaws, wait, activate runtime weld with current relative pose
    for jn in ('jaw_left_joint', 'jaw_right_joint'):
        d.ctrl[_aid(m, jn)] = -.02
    __import__('mujoco').mj_step(m, d, nstep=160)
    R1 = d.xmat[rid].reshape(3, 3); p1 = d.xpos[rid].copy(); q1 = d.xquat[rid].copy()
    relpos = R1.T @ (d.xpos[bid] - p1); relquat = _qmul(_qconj(q1), d.xquat[bid])
    m.eq_data[eqid, 3:10] = np.r_[relpos, relquat]
    d.eq_active[eqid] = 1
    events.append({'step': 'grasp_weld', 'block': d.xpos[bid].tolist(), 'weld_active': True})
    # 3) lift with the real lift joint (position servo)
    d.ctrl[_aid(m, 'lift_joint')] = qts['lift_joint'] + .35
    __import__('mujoco').mj_step(m, d, nstep=260)
    lifted = d.xpos[bid].copy()
    events.append({'step': 'lift', 'block': lifted.tolist()})
    # 4) scripted base relocation to tower7 (2.7, 2.7), yaw 0; set block qpos to satisfy weld
    qts2 = {'lift_joint': 1.125 - (.721 + .295), 'reach_joint': .35,
            'jaw_left_joint': -.02, 'jaw_right_joint': -.02}
    d.qpos[:7] = [2.7 - .52, 2.7, .721, 1, 0, 0, 0]
    d.qvel[:] = 0
    for jn, v in qts2.items():
        d.qpos[int(m.joint(jn).qposadr[0])] = v
        d.ctrl[_aid(m, jn)] = v
    __import__('mujoco').mj_forward(m, d)
    R1 = d.xmat[rid].reshape(3, 3); p1 = d.xpos[rid]; q1 = d.xquat[rid]
    newp = p1 + R1 @ relpos; newq = _qmul(q1, relquat)
    j = m.body_jntadr[bid]; qa = m.jnt_qposadr[j]
    d.qpos[qa:qa+3] = newp; d.qpos[qa+3:qa+7] = newq
    d.qvel[:] = 0
    __import__('mujoco').mj_forward(m, d)
    __import__('mujoco').mj_step(m, d, nstep=60)
    events.append({'step': 'place_above_tower7', 'block': d.xpos[bid].tolist()})
    # 5) release: deactivate weld, open jaws, lift clear, let block settle on tower
    d.eq_active[eqid] = 0
    d.ctrl[_aid(m, 'jaw_left_joint')] = .05
    d.ctrl[_aid(m, 'jaw_right_joint')] = .05
    d.ctrl[_aid(m, 'lift_joint')] = qts2['lift_joint'] + .12
    __import__('mujoco').mj_step(m, d, nstep=400)
    after = tower_points(m, d)
    return {
        'block': blk, 'start_xyz': b0.tolist(), 'lifted_xyz': lifted.tolist(),
        'final_xyz': d.xpos[bid].tolist(), 'weld_active_before_release': True,
        'weld_active_after': bool(d.eq_active[eqid]),
        'tower_points_before': before, 'tower_points_after': after,
        'delta_tower_points': {k: after['points'][k] - before['points'][k] for k in ('red', 'blue')},
        'events': events, 'ncon': int(d.ncon),
    }


if __name__ == '__main__':
    import json
    print(json.dumps(run_grasp_place(), ensure_ascii=False, indent=2))
