# -*- coding: utf-8 -*-
"""V4 完整计分（transport/塔/五色石/保护法则/终局排序）按 match.js 规则回归。"""
import unittest

import mujoco as mj

from physim.competition import load_scene_model
from physim.v4_score import score_state
from physim.grasp_place import run_grasp_place, run_flip_cap, run_autonomous_flip


class V4ScoreTest(unittest.TestCase):
    def test_snapshot_recomputed_by_rules(self):
        m = load_scene_model(); d = mj.MjData(m); mj.mj_forward(m, d)
        s = score_state(m, d)
        # snapshot red.score=705 was stale after the ball state was reset to ready; rules -> ball 0
        self.assertEqual(s['sides']['red']['score'], 455)
        self.assertEqual(s['sides']['blue']['score'], 350)
        self.assertEqual(s['sides']['red']['points'], {'transport': 105, 'l1': 110, 'l2': 240, 'ball': 0})
        self.assertEqual(s['sides']['blue']['points'], {'transport': 90, 'l1': 100, 'l2': 160, 'ball': 0})
        self.assertTrue(s['sides']['red']['protected']); self.assertTrue(s['sides']['blue']['protected'])
        self.assertEqual(s['winner'], 'red')
        self.assertEqual(s['tiebreak']['rule'], 'total')
        # snapshot old points agree except the stale ball 250
        import json
        snap = json.loads(__import__('pathlib').Path('config/web_midgame_snapshot.json').read_text())
        for side in ('red', 'blue'):
            for k in ('transport', 'l1', 'l2'):
                self.assertEqual(scores := s['sides'][side]['points'][k], snap[side]['points'][k], (side, k))

    def test_block_stack_delivery_scores_15_block_points(self):
        r = run_grasp_place()
        self.assertEqual(r['v4_delta']['red'], 25)   # +20 layer1 + 5 transport
        self.assertEqual(r['v4_delta']['blue'], 0)
        self.assertEqual(r['v4_before']['sides']['red']['score'], 455)
        self.assertEqual(r['v4_after']['sides']['red']['score'], 480)
        self.assertEqual(r['v4_after']['sides']['red']['points']['transport'], 110)
        self.assertEqual(r['v4_after']['sides']['red']['blocksDelivered'], 16)

    def test_flip_scores_40_and_tiebreak_ball(self):
        r = run_flip_cap()
        self.assertEqual(r['v4_delta'], {'red': 40, 'blue': -40})
        self.assertEqual(r['v4_after']['sides']['red']['score'], 495)  # 455 + 40; ball unchanged 0
        self.assertEqual(r['v4_after']['sides']['blue']['score'], 310)
        self.assertEqual(r['v4_after']['sides']['red']['full'], 3)
        self.assertEqual(r['v4_after']['sides']['blue']['full'], 1)
        # ball 250: rules override; blue would lead 560 > 495
        m = load_scene_model(); d = mj.MjData(m); mj.mj_forward(m, d)
        s = score_state(m, d, ball_owner='blue')
        self.assertEqual(s['sides']['blue']['points']['ball'], 250)
        self.assertEqual(s['sides']['blue']['score'], 600)
        self.assertEqual(s['winner'], 'blue')

    def test_autonomous_flip_full_score(self):
        r = run_autonomous_flip()
        self.assertEqual(r['v4_delta'], {'red': 40, 'blue': -40})
        self.assertEqual(r['v4_after']['sides']['red']['score'], 495)
        self.assertEqual(r['v4_after']['sides']['blue']['score'], 310)


if __name__ == '__main__':
    unittest.main()
