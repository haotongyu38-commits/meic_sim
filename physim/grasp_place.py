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
                orig = _side_of(name)
                side = orig
                if kind == "cap":
                    # cap_o4 (red) red face local +z; cap_o5 (blue) red face local -z.
                    # A real 180-deg wrist flip reverses R[2,2], hence ownership.
                    rzz = float(d.xmat[bid].reshape(3, 3)[2, 2])
                    red_up = (rzz > 0) if orig == "red" else (rzz < 0)
                    side = "red" if red_up else "blue"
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


def run_grasp_place(seed=7, return_state=False):
    """Pick stock red block -> lift -> place on tower7 (blue L1, 1 block) -> release.

    Returns evidence dict incl. positions before/after, weld status, tower points.
    """
    m = load_scene_model()
    d = __import__('mujoco').MjData(m)
    __import__('mujoco').mj_forward(m, d)
    blk = 'prop_red_block_00'
    bid = __import__('mujoco').mj_name2id(m, __import__('mujoco').mjtObj.mjOBJ_BODY, blk)
    rid = __import__('mujoco').mj_name2id(m, __import__('mujoco').mjtObj.mjOBJ_BODY, 'wrist_link')
    eqid = __import__('mujoco').mj_name2id(m, __import__('mujoco').mjtObj.mjOBJ_EQUALITY, 'grasp_' + blk)
    before = tower_points(m, d)
    from .v4_score import score_state
    score_before = score_state(m, d)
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
    score_after = score_state(m, d, delivered_blocks={'red': 1})  # stock block delivered to tower7
    out = {
        'block': blk, 'start_xyz': b0.tolist(), 'lifted_xyz': lifted.tolist(),
        'final_xyz': d.xpos[bid].tolist(), 'weld_active_before_release': True,
        'weld_active_after': bool(d.eq_active[eqid]),
        'tower_points_before': before, 'tower_points_after': after,
        'delta_tower_points': {k: after['points'][k] - before['points'][k] for k in ('red', 'blue')},
        'v4_before': score_before, 'v4_after': score_after,
        'v4_delta': {k: score_after['sides'][k]['score'] - score_before['sides'][k]['score'] for k in ('red', 'blue')},
        'events': events, 'ncon': int(d.ncon),
    }
    if return_state:
        out['_model'] = m; out['_data'] = d
    return out


if __name__ == '__main__':
    import json
    print(json.dumps(run_grasp_place(), ensure_ascii=False, indent=2))


def run_flip_cap(seed=7):
    """Grasp a blue-owned cap on full tower2 (L1), lift clear, rotate wrist pi, put back, release.

    Returns evidence incl. cap orientation Rzz before/after and V4 tower score delta.
    """
    import mujoco as mj
    m = load_scene_model(); d = mj.MjData(m); mj.mj_forward(m, d)
    cap = 'prop_tower_2_2_blue'
    bid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, cap)
    rid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, 'wrist_link')
    eqid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_EQUALITY, 'grasp_' + cap)
    top = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, 'prop_tower_2_1_blue')
    low = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, 'prop_tower_2_0_blue')
    before = tower_points(m, d)
    from .v4_score import score_state
    score_before = score_state(m, d)
    c0 = d.xpos[bid].copy(); rzz0 = float(d.xmat[bid].reshape(3, 3)[2, 2])
    # approach tower2 cap at L1 (2.7,-2.7,1.4) from the west, yaw 0, on L1 top
    qts = {'lift_joint': 1.4 - (.721 + .295), 'reach_joint': .35, 'wrist_joint': 0.0,
           'jaw_left_joint': .07, 'jaw_right_joint': .07}
    d.qpos[:7] = [2.7 - .52, -2.7, .721, 1, 0, 0, 0]; d.qvel[:] = 0
    for jn, v in qts.items():
        d.qpos[int(m.joint(jn).qposadr[0])] = v
        d.ctrl[_aid(m, jn)] = v
    mj.mj_forward(m, d); mj.mj_step(m, d, nstep=40)
    for jn in ('jaw_left_joint', 'jaw_right_joint'):
        d.ctrl[_aid(m, jn)] = -.02
    mj.mj_step(m, d, nstep=160)
    R1 = d.xmat[rid].reshape(3, 3); p1 = d.xpos[rid].copy(); q1 = d.xquat[rid].copy()
    relpos = R1.T @ (d.xpos[bid] - p1); relquat = _qmul(_qconj(q1), d.xquat[bid])
    m.eq_data[eqid, 3:10] = np.r_[relpos, relquat]; d.eq_active[eqid] = 1
    # high clearance: jaw radius .238 must not sweep the tower mid/top blocks
    d.ctrl[_aid(m, 'lift_joint')] = qts['lift_joint'] + .40
    mj.mj_step(m, d, nstep=250)
    lifted = d.xpos[bid].copy()
    d.ctrl[_aid(m, 'wrist_joint')] = math.pi
    mj.mj_step(m, d, nstep=450)
    flipped = d.xpos[bid].copy(); rzz_flipped = float(d.xmat[bid].reshape(3, 3)[2, 2])
    d.ctrl[_aid(m, 'lift_joint')] = qts['lift_joint']
    mj.mj_step(m, d, nstep=220)
    d.eq_active[eqid] = 0
    d.ctrl[_aid(m, 'jaw_left_joint')] = .06
    d.ctrl[_aid(m, 'jaw_right_joint')] = .06
    d.ctrl[_aid(m, 'lift_joint')] = qts['lift_joint'] + .14
    mj.mj_step(m, d, nstep=400)
    after = tower_points(m, d)
    score_after = score_state(m, d)
    rzz_after = float(d.xmat[bid].reshape(3, 3)[2, 2])
    return {
        'cap': cap, 'start_xyz': c0.tolist(), 'lifted_xyz': lifted.tolist(),
        'flipped_xyz': flipped.tolist(), 'final_xyz': d.xpos[bid].tolist(),
        'rzz_start': rzz0, 'rzz_flipped': rzz_flipped, 'rzz_final': rzz_after,
        'wrist_angle': float(d.qpos[int(m.joint('wrist_joint').qposadr[0])]),
        'top_block_final': d.xpos[top].tolist(), 'low_block_final': d.xpos[low].tolist(),
        'tower_points_before': before, 'tower_points_after': after,
        'delta_tower_points': {k: after['points'][k] - before['points'][k] for k in ('red', 'blue')},
        'delta_full': {k: after['full'][k] - before['full'][k] for k in ('red', 'blue')},
        'v4_before': score_before, 'v4_after': score_after,
        'v4_delta': {k: score_after['sides'][k]['score'] - score_before['sides'][k]['score'] for k in ('red', 'blue')},
        'weld_active_after': bool(d.eq_active[eqid]),
    }


def drive_base_to(m, d, target_xy, target_yaw=0.0, speed=0.16, tol=0.02, timeout_s=25.0):
    """Real four-swerve-wheel drive on the flat L1 platform (no base teleport)."""
    from .paths import ensure_meic_livo
    ensure_meic_livo()
    from .full_field import drive
    base = __import__('mujoco').mj_name2id(m, __import__('mujoco').mjtObj.mjOBJ_BODY, 'base')

    def yaw_now():
        R = d.xmat[base].reshape(3, 3)
        return math.atan2(R[1, 0], R[0, 0])

    def wrap(a):
        return math.atan2(math.sin(a), math.cos(a))

    steps = int(round(timeout_s / 0.0025))
    t0 = float(d.time)
    hit = False
    for _ in range(steps):
        x, y = d.xpos[base][:2]
        dx, dy = target_xy[0] - x, target_xy[1] - y
        dist = math.hypot(dx, dy)
        if dist < tol and abs(wrap(target_yaw - yaw_now())) < 0.06:
            hit = True
            break
        ux, uy = (dx / dist, dy / dist) if dist > 1e-6 else (0.0, 0.0)
        v = min(speed, max(.02, .9 * dist))
        yaw = yaw_now()
        vxw, vyw = ux * v, uy * v
        vxb = math.cos(yaw) * vxw + math.sin(yaw) * vyw
        vyb = -math.sin(yaw) * vxw + math.cos(yaw) * vyw
        wz = max(-.35, min(.35, 1.8 * wrap(target_yaw - yaw)))
        drive(d, (vxb, vyb, wz))
        __import__('mujoco').mj_step(m, d)
    # brake
    drive(d, (0.0, 0.0, 0.0))
    __import__('mujoco').mj_step(m, d, nstep=80)
    x, y = d.xpos[base][:2]
    return {'reached': hit, 'x': float(x), 'y': float(y), 'yaw': float(yaw_now()),
            'dist_err': float(math.hypot(target_xy[0]-x, target_xy[1]-y)),
            'sim_elapsed_s': float(d.time - t0), 'steps': int(round((d.time - t0) / 0.0025))}


def select_flip_target(m, d, from_xy, base_z=.721):
    """Small value tree over actual tower bodies: only enemy full caps reachable from L1.

    score = 40*level (V4 flip points) + 60 if flipping turns our 2-layer tower full
            - distance penalty; unreachable heights rejected by lift joint range.
    """
    layout = prop_layout()
    chosen = None
    for p in layout:
        if p['kind'] != 'cap' or not p['name'].endswith('_blue'):
            continue
        bid = __import__('mujoco').mj_name2id(m, __import__('mujoco').mjtObj.mjOBJ_BODY, p['name'])
        if bid < 0:
            continue
        zcap = float(d.xpos[bid][2])
        qlift = zcap - base_z - .295
        if not (-.171 <= qlift <= .644):
            continue
        dist = float(np.hypot(d.xpos[bid][0] - from_xy[0], d.xpos[bid][1] - from_xy[1]))
        value = 40 * int(p.get('level', 1)) - 4 * dist
        if chosen is None or value > chosen['value']:
            chosen = {'name': p['name'], 'value': value, 'cap_xyz': d.xpos[bid].tolist(),
                      'tower': p.get('tower'), 'level': p.get('level')}
    return chosen


def run_autonomous_flip(seed=7):
    """Autonomous (wheel-driven) L1 approach + decision-tree target selection + wrist cap flip.

    Starts already on L1 at (1.55,-2.70) — L1 placement is the staging for this mechanism
    demo; everything after that (target selection, wheel approach, grasp, wrist flip,
    release, score) is performed in MuJoCo.  Flat Nav2/lane planning is still out of scope.
    """
    import mujoco as mj
    m = load_scene_model(spawn=(1.55, -2.70, 0.0))
    d = mj.MjData(m)
    d.qpos[2] = .721
    d.qvel[:] = 0
    mj.mj_forward(m, d)
    base = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, 'base')
    before = tower_points(m, d)
    from .v4_score import score_state
    score_before = score_state(m, d)
    # real decision tree: MuJoCo state -> observation -> Nuwa-R1 maxprofit -> action
    action, _obs = maxprofit_select_flip(m, d, side='red')
    if action.get('intent') != 'flip':
        raise RuntimeError('maxprofit did not choose flip: ' + json.dumps(action))
    tid = int(action['towerId'])
    cap_entry = next(p for p in prop_layout()
                     if p['kind'] == 'cap' and int(p.get('tower', -1)) == tid and p['name'].endswith('_blue'))
    cap = cap_entry['name']; bid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, cap)
    target = {'name': cap, 'tower': tid, 'level': int(cap_entry.get('level', 1)),
              'value': round(40 * int(cap_entry.get('level', 1)), 1),
              'cap_xyz': d.xpos[bid].tolist(), 'decision': action}
    # base pose that puts the gripper centre at the cap (yaw 0)
    pose_target = (target['cap_xyz'][0] - (.17 + .35), target['cap_xyz'][1], 0.0)
    drive = drive_base_to_pb2025(m, d, pose_target[:2], target_yaw=pose_target[2])
    achieved = d.xpos[base][:2].copy()
    # mechanism pre-grasp (servo targets) at current pose
    qts = {'lift_joint': target['cap_xyz'][2] - (.721 + .295), 'reach_joint': .35,
           'wrist_joint': 0.0, 'jaw_left_joint': .07, 'jaw_right_joint': .07}
    for jn, v in qts.items():
        d.qpos[int(m.joint(jn).qposadr[0])] = v
        d.ctrl[_aid(m, jn)] = v
    mj.mj_forward(m, d)
    mj.mj_step(m, d, nstep=40)
    for jn in ('jaw_left_joint', 'jaw_right_joint'):
        d.ctrl[_aid(m, jn)] = -.02
    mj.mj_step(m, d, nstep=160)
    rid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, 'wrist_link')
    R1 = d.xmat[rid].reshape(3, 3); p1 = d.xpos[rid].copy(); q1 = d.xquat[rid].copy()
    relpos = R1.T @ (d.xpos[bid] - p1); relquat = _qmul(_qconj(q1), d.xquat[bid])
    eqid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_EQUALITY, 'grasp_' + cap)
    m.eq_data[eqid, 3:10] = np.r_[relpos, relquat]; d.eq_active[eqid] = 1
    d.ctrl[_aid(m, 'lift_joint')] = qts['lift_joint'] + .40
    mj.mj_step(m, d, nstep=250)
    d.ctrl[_aid(m, 'wrist_joint')] = math.pi
    mj.mj_step(m, d, nstep=450)
    rzz_flipped = float(d.xmat[bid].reshape(3, 3)[2, 2])
    d.ctrl[_aid(m, 'lift_joint')] = qts['lift_joint']
    mj.mj_step(m, d, nstep=220)
    d.eq_active[eqid] = 0
    d.ctrl[_aid(m, 'jaw_left_joint')] = .06
    d.ctrl[_aid(m, 'jaw_right_joint')] = .06
    d.ctrl[_aid(m, 'lift_joint')] = qts['lift_joint'] + .14
    mj.mj_step(m, d, nstep=400)
    after = tower_points(m, d)
    score_after = score_state(m, d)
    return {'target': target, 'decision': action, 'start_xy': [1.55, -2.70], 'target_base_xy': list(pose_target[:2]),
            'drive': drive, 'achieved_xy': achieved.tolist(),
            'rzz_flipped': rzz_flipped, 'rzz_final': float(d.xmat[bid].reshape(3, 3)[2, 2]),
            'final_cap_xyz': d.xpos[bid].tolist(), 'weld_active_after': bool(d.eq_active[eqid]),
            'delta_tower_points': {k: after['points'][k] - before['points'][k] for k in ('red', 'blue')},
            'tower_points_after': after,
            'v4_before': score_before, 'v4_after': score_after,
            'v4_delta': {k: score_after['sides'][k]['score'] - score_before['sides'][k]['score'] for k in ('red', 'blue')}}


def _node_exe():
    import shutil
    n = shutil.which('node')
    if n:
        return n
    fallback = '/Applications/DeepSeek Harness.app/Contents/Resources/runtime/primary-runtime/dependencies/node/bin/node'
    return fallback if Path(fallback).exists() else 'node'


def build_maxprofit_obs(m, d, remaining_s=60.0, side='red'):
    """MuJoCo state -> Nuwa-R1 camera-observation schema (same FOV/visible semantics).

    For this L1 mechanism demo the perceived set is the same-level (L1) towers
    reachable from the robot; L2 towers are not offered as flip candidates.
    """
    import mujoco as mj
    base = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, 'base')
    bx, by = d.xpos[base][0], d.xpos[base][1]
    R = d.xmat[base].reshape(3, 3)
    yaw = math.atan2(R[1, 0], R[0, 0])
    snap = json.loads(SNAPSHOT.read_text())
    tp = tower_points(m, d)
    towers = []
    layout = []
    for i, t in enumerate(snap['towers']):
        tx, ty = float(t['x']), -float(t['z']); lvl = int(t['level'])
        layout.append({'id': i, 'x': tx, 'z': float(t['z']), 'level': lvl})
        dist = math.hypot(tx - bx, ty - by)
        # bearing in web convention: atan2(x - px, z - pz); web z = -mujoco y
        bearing = math.atan2(tx - bx, (-ty) - (-by)) - yaw
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        layer_map = {int(k): v for k, v in tp['layers'].get(str(i), {}).items()}
        # camera/model can only resolve the current level's towers in this L1 demo
        observed = [layer_map[k] for k in sorted(layer_map)] if (lvl == 1 and layer_map) else None
        visible = observed is not None and dist <= 6.0 and abs(bearing) <= math.radians(120)
        towers.append({'id': i, 'level': lvl, 'bearing_rad': round(bearing, 4), 'distance_m': round(dist, 3),
                       'observed_layers': observed, 'visible': bool(visible), 'occluded': False,
                       'state': 'visible' if visible else ('remembered' if observed else 'unknown'),
                       'evidence_age_s': 0 if visible else (1.0 if observed else None)})
    return {
        'schema': 'meic_sim.observation.v2', 'side': side, 'remaining_s': float(remaining_s),
        'received_at_s': 0.0,
        'ego': {'pose': {'x': round(bx, 3), 'z': round(-by, 3), 'yaw': round(yaw, 3), 'level': 1},
                'confidence': 0.95, 'vx': 0.0, 'vz': 0.0, 'omega': 0.0,
                'docked': False, 'upper': True, 'penalty_s': 0.0},
        'cargo': [], 'mechanism': {'task': None, 'progress': 0.0, 'gripper_open': 0.8, 'faults': []},
        'towers': towers,
        'transfer_pad': {'bearing_rad': 0.0, 'distance_m': 3.0, 'blocks': None, 'caps': None,
                         'visible': False, 'state': 'unknown', 'evidence_age_s': None},
        'ball': {'status': 'unknown', 'body_position': None, 'visible': False, 'state': 'unknown',
                 'bearing_rad': None, 'distance_m': None, 'evidence_age_s': None},
        'opponent': None, 'static': {'tower_layout': layout}, 'history': []
    }


def maxprofit_select_flip(m, d, side='red', strategy='maxprofit'):
    """Run the real Nuwa-R1 maxprofit JS strategy on a MuJoCo-derived observation."""
    import subprocess
    obs = build_maxprofit_obs(m, d, remaining_s=60.0, side=side)
    script = ROOT / 'Nuwa-R1' / 'scripts' / 'maxprofit_decide.mjs'
    p = subprocess.run([_node_exe(), str(script)], input=json.dumps(obs), capture_output=True,
                       text=True, timeout=30)
    if p.returncode != 0:
        raise RuntimeError('maxprofit bridge failed: ' + p.stderr[-500:])
    action = json.loads(p.stdout)
    return action, obs


def maxprofit_decide_obs(obs, strategy='maxprofit'):
    """Run a Nuwa-R1 JS strategy (default maxprofit) on an observation dict."""
    import subprocess
    script = ROOT / 'Nuwa-R1' / 'scripts' / 'maxprofit_decide.mjs'
    p = subprocess.run([_node_exe(), str(script), strategy], input=json.dumps(obs), capture_output=True,
                       text=True, timeout=30)
    if p.returncode != 0:
        raise RuntimeError('maxprofit bridge failed: ' + p.stderr[-500:])
    return json.loads(p.stdout)


def run_camera_flip(seed=7, strategy='maxprofit', policy_fn=None):
    """D455 RGB-D → tower perception → strategy → wheel drive → wrist flip → re-perceive.

    Closed loop using camera pixels/depth for the observation; no tower-truth layers
    are passed to the decision tree.  Start/end camera viewpoint is (1.20,-2.70) on L1.
    strategy: any registered Nuwa-R1/src/strategy.js name (maxprofit default; drop in
    your own JS strategy there and pass its name).
    policy_fn: optional Python callable(obs)->action; when given, decisions come from
    your own upper-computer code (see scripts/test_camera_policy.py + upper_code/).
    """
    import mujoco as mj
    from .camera_perception import build_camera_observation
    m = load_scene_model()
    d = mj.MjData(m)
    d.qpos[:7] = [1.20, -2.70, .721, 1, 0, 0, 0]
    d.qvel[:] = 0
    mj.mj_forward(m, d)
    from .v4_score import score_state
    score_before = score_state(m, d)
    obs_before, perc_before = build_camera_observation(m, d, remaining_s=60.0, side='red')
    action = (policy_fn(obs_before) if policy_fn is not None
              else maxprofit_decide_obs(obs_before, strategy))
    if action.get('intent') != 'flip':
        raise RuntimeError('camera maxprofit did not choose flip: ' + json.dumps(action))
    tid = int(action['towerId'])
    cap_entry = next(p for p in prop_layout()
                     if p['kind'] == 'cap' and int(p.get('tower', -1)) == tid and p['name'].endswith('_blue'))
    cap = cap_entry['name']; bid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, cap)
    cap_xyz = d.xpos[bid].copy()
    base = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, 'base')
    pose_target = (float(cap_xyz[0]) - (.17 + .35), float(cap_xyz[1]), 0.0)
    drive_to = drive_base_to_pb2025(m, d, pose_target[:2], target_yaw=pose_target[2])
    # ---- wrist flip at current base pose (same sequence as run_autonomous_flip) ----
    qts = {'lift_joint': float(cap_xyz[2]) - (.721 + .295), 'reach_joint': .35,
           'wrist_joint': 0.0, 'jaw_left_joint': .07, 'jaw_right_joint': .07}
    for jn, v in qts.items():
        d.qpos[int(m.joint(jn).qposadr[0])] = v
        d.ctrl[_aid(m, jn)] = v
    mj.mj_forward(m, d); mj.mj_step(m, d, nstep=40)
    for jn in ('jaw_left_joint', 'jaw_right_joint'):
        d.ctrl[_aid(m, jn)] = -.02
    mj.mj_step(m, d, nstep=160)
    rid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, 'wrist_link')
    R1 = d.xmat[rid].reshape(3, 3); p1 = d.xpos[rid].copy(); q1 = d.xquat[rid].copy()
    relpos = R1.T @ (d.xpos[bid] - p1); relquat = _qmul(_qconj(q1), d.xquat[bid])
    eqid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_EQUALITY, 'grasp_' + cap)
    m.eq_data[eqid, 3:10] = np.r_[relpos, relquat]; d.eq_active[eqid] = 1
    d.ctrl[_aid(m, 'lift_joint')] = qts['lift_joint'] + .40
    mj.mj_step(m, d, nstep=250)
    d.ctrl[_aid(m, 'wrist_joint')] = math.pi
    mj.mj_step(m, d, nstep=450)
    rzz_flipped = float(d.xmat[bid].reshape(3, 3)[2, 2])
    d.ctrl[_aid(m, 'lift_joint')] = qts['lift_joint']
    mj.mj_step(m, d, nstep=220)
    d.eq_active[eqid] = 0
    d.ctrl[_aid(m, 'jaw_left_joint')] = .06; d.ctrl[_aid(m, 'jaw_right_joint')] = .06
    d.ctrl[_aid(m, 'lift_joint')] = qts['lift_joint'] + .14
    mj.mj_step(m, d, nstep=400)
    # back up to the camera viewpoint for a fresh RGB-D observation
    drive_back = drive_base_to_pb2025(m, d, (1.20, -2.70), target_yaw=0.0)
    score_after = score_state(m, d)
    obs_after, perc_after = build_camera_observation(m, d, remaining_s=60.0, side='red')
    return {'action': action, 'target_cap': cap, 'drive_to': drive_to, 'drive_back': drive_back,
            'before_layers': perc_before['towers'][tid]['layers'],
            'after_layers': perc_after['towers'][tid]['layers'],
            'obs_before': obs_before, 'obs_after': obs_after,
            'perc_before': perc_before, 'perc_after': perc_after,
            'rzz_flipped': rzz_flipped,
            'v4_before': score_before, 'v4_after': score_after,
            'v4_delta': {k: score_after['sides'][k]['score'] - score_before['sides'][k]['score']
                         for k in ('red', 'blue')}}


def drive_base_to_pb2025(m, d, target_xy, target_yaw=0.0, speed=0.16, tol=0.02,
                         timeout_s=25.0, intermediate=None, control_dt=0.05):
    """Run the ported PB2025 omni PID pursuit controller over a waypoint path on flat L1."""
    from .paths import ensure_meic_livo
    ensure_meic_livo()
    from .full_field import drive
    from .pb2025_nav import PB2025OmniPursuit
    base = __import__('mujoco').mj_name2id(m, __import__('mujoco').mjtObj.mjOBJ_BODY, 'base')
    x0, y0 = float(d.xpos[base][0]), float(d.xpos[base][1])
    pts = [(x0, y0)]
    for p in (intermediate or []):
        pts.append((float(p[0]), float(p[1])))
    pts.append((float(target_xy[0]), float(target_xy[1])))
    # densify straight segments (global path points)
    plan = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(L / 0.02)))
        for k in range(1, n + 1):
            plan.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
    ctrl = PB2025OmniPursuit(control_dt=control_dt, v_linear_min=-speed, v_linear_max=speed,
                             v_angular_min=-.35, v_angular_max=.35)
    ctrl.set_plan(plan, goal_yaw=target_yaw)
    def yaw_now():
        R = d.xmat[base].reshape(3, 3)
        return math.atan2(R[1, 0], R[0, 0])
    steps = int(round(timeout_s / 0.0025)); t0 = float(d.time)
    hit = False; cmd = (0.0, 0.0, 0.0); decimate = max(1, int(round(control_dt / 0.0025)))
    for k in range(steps):
        x, y = d.xpos[base][:2]
        dist = math.hypot(target_xy[0] - x, target_xy[1] - y)
        yawerr = abs(math.atan2(math.sin(target_yaw - yaw_now()), math.cos(target_yaw - yaw_now())))
        if dist < tol and yawerr < 0.06:
            hit = True; break
        if k % decimate == 0:
            # body velocity feedback for velocity-scaled lookahead
            R = d.xmat[base].reshape(3, 3)
            vxw, vyw = float(d.qvel[0]), float(d.qvel[1])
            vxb = R[0, 0] * vxw + R[1, 0] * vyw
            vyb = R[0, 1] * vxw + R[1, 1] * vyw
            cmd = ctrl.compute((x, y, yaw_now()), (vxb, vyb, 0.0))
        drive(d, cmd)
        __import__('mujoco').mj_step(m, d)
    drive(d, (0.0, 0.0, 0.0))
    __import__('mujoco').mj_step(m, d, nstep=80)
    x, y = d.xpos[base][:2]
    return {'reached': hit, 'x': float(x), 'y': float(y), 'yaw': float(yaw_now()),
            'dist_err': float(math.hypot(target_xy[0] - x, target_xy[1] - y)),
            'sim_elapsed_s': float(d.time - t0), 'steps': int(round((d.time - t0) / 0.0025)),
            'controller': 'pb2025_omni_pid_pursuit', 'waypoints': len(intermediate or []) + 2}
