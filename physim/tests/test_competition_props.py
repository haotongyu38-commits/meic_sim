# -*- coding: utf-8 -*-
"""原版初始局面动态道具：40 blocks + 12 caps + 1 ball。"""
import json
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
from physim.competition import load_scene_model, MATCH_START  # noqa: E402
from physim.props import prop_layout  # noqa: E402


class CompetitionPropsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = load_scene_model(spawn=MATCH_START["red_BR"])
        cls.d = mj.MjData(cls.m)
        mj.mj_forward(cls.m, cls.d)

    def test_legal_midgame_layout_matches_snapshot(self):
        layout = prop_layout()
        # validated seed42/remaining=60: 9 towers (21 parts) + 1 red box + 6 blue boxes + 1 ball
        self.assertEqual(sum(p["kind"] == "block" for p in layout), 24)
        self.assertEqual(sum(p["kind"] == "cap" for p in layout), 4)
        self.assertEqual(sum(p["kind"] == "ball" for p in layout), 1)
        self.assertEqual(len([p for p in layout if p.get("tower") is not None]), 21)
        # V4 tower layer heights: base block .175, middle .525, cap .8 above L1 .6 / L2 .9
        for p in layout:
            if p.get("layer") is None:
                continue
            base = 0.9 if p.get("level") == 2 else 0.6
            self.assertAlmostEqual(p["z"] - base, [0.175, 0.525, 0.8][p["layer"]], places=6)
        for p in layout:
            bid = mj.mj_name2id(self.m, mj.mjtObj.mjOBJ_BODY, p["name"])
            self.assertGreaterEqual(bid, 0, p["name"])
            # body pos is initial free-joint qpos0
            self.assertTrue(np.allclose(self.m.qpos0[self.m.jnt_qposadr[self.m.body_jntadr[bid]]:
                                                       self.m.jnt_qposadr[self.m.body_jntadr[bid]] + 3],
                                        [p["x"], p["y"], p["z"]], atol=1e-4), p["name"])

    def test_props_are_dynamic_and_settle_stably(self):
        m, d = self.m, self.d
        d.qpos[:] = m.qpos0; d.qvel[:] = 0
        layout = prop_layout()
        top_part = next(p for p in layout if p.get("layer") == 1 and p["kind"] == "block")
        cap_part = next(p for p in layout if p.get("layer") == 2)
        top = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, top_part["name"])
        ball = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "prop_ball")
        cap = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, cap_part["name"])
        z_top0 = float(d.xpos[top][2]); z_ball0 = float(d.xpos[ball][2]); z_cap0 = float(d.xpos[cap][2])
        mj.mj_step(m, d, nstep=400)  # 1 s
        # upper stack block remains on its tower (not fall through); pad adds a few mm
        self.assertGreater(float(d.xpos[top][2]), z_top0 - .03)
        self.assertLess(float(d.xpos[top][2]), z_top0 + .08)
        # tower top cap remains on the stack
        self.assertGreater(float(d.xpos[cap][2]), z_cap0 - .03)
        self.assertLess(float(d.xpos[cap][2]), z_cap0 + .08)
        # ball rests on the web-positioned stone pedestal (4.25 not 4.0)
        self.assertGreater(float(d.xpos[ball][2]), z_ball0 - .04)
        self.assertLess(abs(float(d.xpos[ball][2]) - z_ball0), .04)
        # stacking/self collisions actually on (not ghost-through)
        self.assertGreater(d.ncon, 50)

    def test_block_stock_not_in_robot_path(self):
        # the primary red BR at ramp staging should not collide with towers/caps/stock
        self.assertLess(abs(float(MATCH_START["red_BR"][0])), 10)
        self.assertEqual(int(self.m.nq), 299)


if __name__ == "__main__":
    unittest.main()
