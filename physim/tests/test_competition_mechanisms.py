# -*- coding: utf-8 -*-
"""四台原版车的升降/伸缩/双夹爪机构自由度与初始外观回归。"""
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
from physim.competition import load_scene_model, scene_option, MATCH_START  # noqa: E402


class CompetitionMechanismTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = load_scene_model(spawn=(-4.35, -5.15, 0.0))  # yaw 0 makes local x/y == world x/y for the motion test
        cls.d = mj.MjData(cls.m)
        mj.mj_forward(cls.m, cls.d)

    def test_all_four_vehicles_have_lift_reach_jaws(self):
        m = self.m
        for prefix in ("", "red_TR_", "blue_TR_", "blue_BR_"):
            for jn in ("lift_joint", "reach_joint", "wrist_joint", "jaw_left_joint", "jaw_right_joint"):
                jid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, prefix + jn)
                self.assertGreaterEqual(jid, 0, prefix + jn)
        self.assertAlmostEqual(float(m.jnt_range[m.joint("lift_joint").id][0]), -0.171, places=3)
        self.assertAlmostEqual(float(m.jnt_range[m.joint("lift_joint").id][1]), 0.644, places=3)
        self.assertAlmostEqual(float(m.jnt_range[m.joint("reach_joint").id][1]), 0.418, places=3)
        self.assertAlmostEqual(float(m.jnt_range[m.joint("jaw_left_joint").id][1]), 0.075, places=3)
        self.assertAlmostEqual(float(m.jnt_range[m.joint("wrist_joint").id][0]), -3.14159, places=2)
        self.assertAlmostEqual(float(m.jnt_range[m.joint("wrist_joint").id][1]), 3.14159, places=2)
        self.assertEqual(int(m.nu), 68)
        # collision boxes for lift/reach/jaws exist per vehicle
        for prefix in ("", "red_TR_", "blue_TR_", "blue_BR_"):
            for gn in ("lift_collision_l", "lift_collision_r", "reach_collision_l", "reach_collision_r",
                       "jaw_left_collision", "jaw_right_collision"):
                self.assertGreaterEqual(mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, prefix + gn), 0, prefix + gn)
        # simple auxiliary stair rollers (retracted at q=0) on all four vehicles
        for prefix in ("", "red_TR_", "blue_TR_", "blue_BR_"):
            for cs in ("left", "right"):
                for jn in ("climb_" + cs + "_joint", "climb_" + cs + "_wheel_joint"):
                    self.assertGreaterEqual(mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, prefix + jn), 0, prefix + jn)
                self.assertGreaterEqual(mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, prefix + "climb_" + cs + "_tire"), 0)

    def test_primary_mechanism_moves_bodies_and_meshes(self):
        m, d = self.m, self.d
        d.qpos[:] = m.qpos0
        d.qvel[:] = 0
        mj.mj_forward(m, d)
        lift = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "lift_link")
        reach = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "reach_link")
        jl = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "jaw_left_link")
        jr = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "jaw_right_link")
        z0, x0 = float(d.xpos[lift][2]), float(d.xpos[reach][0])
        yl0, yr0 = float(d.xpos[jl][1]), float(d.xpos[jr][1])
        for jn, val in (("lift_joint", .30), ("reach_joint", .25),
                        ("jaw_left_joint", .06), ("jaw_right_joint", .06)):
            d.qpos[int(m.joint(jn).qposadr[0])] = val
        mj.mj_forward(m, d)
        self.assertAlmostEqual(float(d.xpos[lift][2]) - z0, .30, places=4)
        self.assertAlmostEqual(float(d.xpos[reach][0]) - x0, .25, places=4)
        self.assertAlmostEqual(float(d.xpos[jl][1]) - yl0, .06, places=4)
        self.assertAlmostEqual(float(d.xpos[jr][1]) - yr0, -.06, places=4)
        mj.mj_step(m, d, nstep=5)
        self.assertTrue(np.isfinite(d.qpos).all())

    def test_mechanics_are_in_default_zero_pose_no_extra_torque(self):
        m, d = self.m, self.d
        d.qpos[:] = m.qpos0
        d.qvel[:] = 0
        mj.mj_step(m, d, nstep=50)
        for jn in ("lift_joint", "reach_joint", "wrist_joint", "jaw_left_joint", "jaw_right_joint"):
            self.assertLess(abs(float(d.qpos[int(m.joint(jn).qposadr[0])])), 0.02, jn)
        opt = scene_option()
        self.assertEqual(int(opt.geomgroup[3]), 0)


if __name__ == "__main__":
    unittest.main()
