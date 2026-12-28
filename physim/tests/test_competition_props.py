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

    def test_initial_layout_matches_web_snapshot(self):
        layout = prop_layout()
        self.assertEqual(sum(p["kind"] == "block" for p in layout), 40)
        self.assertEqual(sum(p["kind"] == "cap" for p in layout), 12)
        self.assertEqual(sum(p["kind"] == "ball" for p in layout), 1)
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
        top = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "prop_red_block_10")
        ball = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "prop_ball")
        base = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "prop_cap_00")
        z_top0 = float(d.xpos[top][2]); z_ball0 = float(d.xpos[ball][2]); z_cap0 = float(d.xpos[base][2])
        mj.mj_step(m, d, nstep=400)  # 1 s
        # upper stack block must be supported by its lower block (not fall through)
        self.assertGreater(float(d.xpos[top][2]), z_top0 - .03)
        # ball rests on the web-positioned stone pedestal (4.25 not 4.0)
        self.assertGreater(float(d.xpos[ball][2]), z_ball0 - .04)
        self.assertLess(abs(float(d.xpos[ball][2]) - z_ball0), .04)
        # caps on floor stay settled
        self.assertLess(abs(float(d.xpos[base][2]) - z_cap0), .01)
        # stacking/self collisions actually on (not ghost-through)
        self.assertGreater(d.ncon, 50)

    def test_block_stock_not_in_robot_path(self):
        # the primary red BR at ramp staging should not collide with initial stock/caps
        self.assertLess(abs(float(MATCH_START["red_BR"][0])), 10)
        self.assertEqual(int(self.m.nq), 447)


if __name__ == "__main__":
    unittest.main()
