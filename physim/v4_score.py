# -*- coding: utf-8 -*-
"""V4 比赛计分（严格复刻 Nuwa-R1/src/match.js 的 score()/finish() 规则）。

- 塔体分：i=0/1/2 层分别 (10<<i)*level；归属看实际 layer 颜色。
- transport：5 * (blocksDelivered + capsDelivered - held_on_buzzer)；本模块默认
  held=0（正常进行中分数；终场 audit 才扣手中块）。
- 五色石：250 分，仅 ballOwner == side 时。
- 保护法则：full>=2 且至少一个满塔在 level2 或 x==0（公共塔）；一旦 protected
  即保持（与 match.js 一致；本模块从快照 protected 标志开始，不会清掉）。
- 终局排序：总分 → 五色石 → 同色塔顶数 → L2 得分件数 → L1 得分件数；
  仍同分则需裁判评定。

重要（规则诚实）：快照 config/web_midgame_snapshot.json 为了在中局显示五色石，
曾把 ball.owner 从 red 清成 null/ready，但旧 red.score 里还留着 250。这里按
**当前 ball.owner=null** 重算，所以初始分不是旧字段 705/350，而是 455/350。
"""
from __future__ import annotations

import json
from pathlib import Path

from .props import SNAPSHOT
from .grasp_place import tower_points

ROOT = Path(__file__).resolve().parents[1]


def _snapshot():
    return json.loads(SNAPSHOT.read_text())


def score_state(m, d, *, delivered_blocks=0, delivered_caps=0,
                ball_owner=None, held=None, use_snapshot_protected=True):
    """Score current MuJoCo state with V4 rules (tower parts/orientation read live).

    delivered_blocks/caps: additional deliveries since the snapshot (e.g. a scripted
    stock->tower place); ball_owner overrides snapshot ball.owner if given.
    """
    snap = _snapshot()
    tp = tower_points(m, d)
    layers = {int(k): v for k, v in tp['layers'].items()}
    sides = ('red', 'blue')
    l1 = {s: 0 for s in sides}; l2 = {s: 0 for s in sides}; full = {s: 0 for s in sides}
    for i, t in enumerate(snap['towers']):
        level = int(t['level'])
        for layer, side in layers.get(i, {}).items():
            if side not in sides:
                continue
            if level == 2:
                l2[side] += 1
            else:
                l1[side] += 1
            if int(layer) == 2:
                full[side] += 1
    shared_full = {s: 0 for s in sides}
    for i, t in enumerate(snap['towers']):
        if int(t['level']) == 2 or float(t['x']) == 0.0:
            if layers.get(i, {}).get(2) in sides:
                shared_full[layers[i][2]] += 1

    protected = {}
    for side in sides:
        prev = bool(snap[side].get('protected', False))
        achieved = full[side] >= 2 and shared_full[side] >= 1
        protected[side] = bool(use_snapshot_protected and prev or achieved)

    if ball_owner is None:
        ball_owner = (snap.get('ball') or {}).get('owner')
    if held is None:
        held = {s: 0 for s in sides}
    out = {'sides': {}, 'ball_owner': ball_owner, 'tiebreak': None}
    def _delta(value, side):
        if isinstance(value, dict):
            return int(value.get(side, 0))
        return int(value or 0)
    for side in sides:
        blocks_delivered = int(snap[side].get('blocksDelivered', 0)) + _delta(delivered_blocks, side)
        caps_delivered = int(snap[side].get('capsDelivered', 0)) + _delta(delivered_caps, side)
        transport = (blocks_delivered + caps_delivered - int(held.get(side, 0))) * 5
        # match.js: l1 = sum((10<<i)*level) for L1 tower own parts; l2 for L2 tower own
        l1pts = 0; l2pts = 0
        for i, t in enumerate(snap['towers']):
            level = int(t['level'])
            for layer, s in layers.get(i, {}).items():
                if s != side:
                    continue
                if level == 2:
                    l2pts += (10 << int(layer)) * level
                else:
                    l1pts += (10 << int(layer)) * level
        ball = 250 if ball_owner == side else 0
        points = {'transport': transport, 'l1': l1pts, 'l2': l2pts, 'ball': ball}
        out['sides'][side] = {
            'score': sum(points.values()), 'points': points,
            'blocksDelivered': blocks_delivered, 'capsDelivered': caps_delivered,
            'full': full[side], 'l1Count': l1[side], 'l2Count': l2[side],
            'protected': protected[side], 'sharedFull': shared_full[side],
        }
    r, b = out['sides']['red'], out['sides']['blue']
    rules = [('total', r['score'] - b['score']), ('ball', r['points']['ball'] - b['points']['ball']),
             ('full', r['full'] - b['full']), ('l2Count', r['l2Count'] - b['l2Count']),
             ('l1Count', r['l1Count'] - b['l1Count'])]
    out['tiebreak'] = next(({'winner': ('red' if delta > 0 else 'blue'), 'rule': name, 'delta': delta}
                            for name, delta in rules if delta != 0), None)
    out['winner'] = out['tiebreak']['winner'] if out['tiebreak'] else None
    out['leader'] = out['winner']
    return out


if __name__ == '__main__':
    from .competition import load_scene_model
    import mujoco as mj
    m = load_scene_model(); d = mj.MjData(m); mj.mj_forward(m, d)
    print(json.dumps(score_state(m, d), ensure_ascii=False, indent=2))
