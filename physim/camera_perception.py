# -*- coding: utf-8 -*-
"""D455 RGB-D -> 观测：只用相机像素/深度恢复塔层颜色与球，不读塔体真值。

方法：D455 RGB + aligned depth 反投影到世界点 → 按已知塔位（survey layout）做
空间分箱 → 各层 z 区间内红/蓝像素多数投票。帽（第 3 层）是红蓝双面体，按**上半带**
（cap_o5 蓝朝上时上半带蓝；翻 180° 后上半带红）判定归属；与 V4 cap 朝向规则一致。
"""
from __future__ import annotations

import json
import math

import numpy as np

from .d455 import render_d455
from .props import SNAPSHOT

ROOT_SNAP = SNAPSHOT


def _masks(rgb):
    a = rgb.astype(np.float32) / 255.0
    R, G, B = a[..., 0], a[..., 1], a[..., 2]
    red = (R > .45) & (R > 1.6 * G) & (R > 1.6 * B)
    blue = (B > .45) & (B > 1.4 * R) & (B > 1.4 * G)
    yellow = (R > .5) & (G > .32) & (B < .32) & (R > 1.2 * B)
    return red, blue, yellow


def perceive_towers(model, data, width=640, height=480, min_px=24, tower_radius=0.32,
                    *, camera_to_map=None):
    """Render one D455 frame, backproject it, and classify each tower's observed layers."""
    import mujoco as mj
    r = render_d455(model, data, width=width, height=height)
    rgb, dep, valid = r['rgb'], r['depth_m'], r['valid']
    H, W = dep.shape
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    z = dep[valid]
    xo = (u[valid] - r['cx']) / r['fx'] * z
    yo = (v[valid] - r['cy']) / r['fy'] * z
    if camera_to_map is None:
        cid = mj.mj_name2id(model, mj.mjtObj.mjOBJ_CAMERA, 'd455_color')
        R, p0 = data.cam_xmat[cid].reshape(3, 3), data.cam_xpos[cid]
    else:
        # Renderer axes (+x right, +y up, -z forward), expressed in map.
        R, p0 = camera_to_map
    pts = np.stack([xo, -yo, -z], axis=1) @ R.T + p0
    red, blue, _ = _masks(rgb)
    red, blue = red[valid], blue[valid]
    snap = json.loads(ROOT_SNAP.read_text())
    out = []
    for i, tw in enumerate(snap['towers']):
        cx, cy, level = float(tw['x']), -float(tw['z']), int(tw['level'])
        base = .9 if level == 2 else .6
        sel = (np.abs(pts[:, 0] - cx) <= tower_radius) & (np.abs(pts[:, 1] - cy) <= tower_radius) \
              & (pts[:, 2] > base - .02) & (pts[:, 2] < base + .92)
        tower_pts = pts[sel]
        zz = tower_pts[:, 2] - base
        rr, bb = red[sel], blue[sel]
        # layer z windows (relative to L1 .6 / L2 .9 base): block .0-.35, .35-.70; cap .70-.90
        wins = [(.0, .35), (.35, .70), (.70, .90)]
        cols, counts = [], []
        cap_surface_z = None
        for layer, (lo, hi) in enumerate(wins):
            if layer < 2:
                k = (zz >= lo) & (zz < hi)
            else:
                # cap: red/blue double-sided; decide owner by top half (z rel .80-.90)
                k = (zz >= .80) & (zz < hi)
            nc, nr, nb = int(k.sum()), int((k & rr).sum()), int((k & bb).sum())
            counts.append([nc, nr, nb])
            colored = nr + nb
            if colored < min_px or max(nr, nb) / colored < .65:
                break
            is_red = nr > nb
            cols.append('red' if is_red else 'blue')
            if layer == 2:
                cap_surface_z = float(np.quantile(tower_pts[k & (rr if is_red else bb), 2], .90))
        layers = cols if cols else None
        out.append({'id': i, 'level': level, 'layers': layers,
                    'visible': bool(layers is not None), 'pixel_counts': counts,
                    'center': [cx, cy, base], 'cap_surface_z_m': cap_surface_z})
    return {'towers': out, 'rgb': rgb, 'depth_m': dep, 'valid': valid,
            'camera': r['camera'], 'width': W, 'height': H}


def build_camera_observation(model, data, *, remaining_s=60.0, side='red',
                             base_pose_in_map=None, camera_to_map=None):
    """Build the Nuwa-R1 observation using D455 perception for tower layers (not truth)."""
    import mujoco as mj
    base = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, 'base')
    if base_pose_in_map is None:
        bx, by = data.xpos[base][:2]
        R = data.xmat[base].reshape(3, 3)
        heading = math.atan2(R[1, 0], R[0, 0])
    else:
        bx, by, heading = base_pose_in_map
    yaw = math.remainder(heading - math.pi / 2, 2 * math.pi)
    snap = json.loads(ROOT_SNAP.read_text())
    perc = perceive_towers(model, data, camera_to_map=camera_to_map)
    towers = []
    layout = []
    for i, tw in enumerate(snap['towers']):
        tx, ty = float(tw['x']), -float(tw['z']); lvl = int(tw['level'])
        layout.append({'id': i, 'x': tx, 'z': float(tw['z']), 'level': lvl})
        dist = math.hypot(tx - bx, ty - by)
        bearing = math.atan2(ty - by, tx - bx) - heading
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        p = perc['towers'][i]
        towers.append({'id': i, 'level': lvl, 'bearing_rad': round(bearing, 4), 'distance_m': round(dist, 3),
                       'observed_layers': p['layers'], 'visible': bool(p['visible']), 'occluded': False,
                       'state': 'visible' if p['visible'] else 'unknown',
                       'evidence_age_s': 0 if p['visible'] else None})
    obs = {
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
    return obs, perc
