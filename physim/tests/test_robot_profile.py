# -*- coding: utf-8 -*-
"""P07：robot_profile 可切换；默认是明确标注的参数化四舵轮样车，不冒充实车 URDF。"""
import dataclasses
import os
import sys
import unittest

import mujoco as mj

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, 'meic_livo/ros/meic_livo'))

from physim.robot_profile import load_robot_profile  # noqa: E402
from physim.full_field import scene, drive, spawn_at_ramp_bottom  # noqa: E402


class RobotProfileTest(unittest.TestCase):
    def test_default_profile_comes_from_nuwa_v4_zip(self):
        p = load_robot_profile()
        self.assertEqual(p.drive, "four_swerve")
        self.assertEqual(len(p.modules), 4)
        self.assertEqual(p.status, "illustrative_from_vehicle_js")
        self.assertEqual(p.urdf, "robots/br_nuwa_v4.urdf")
        self.assertAlmostEqual(p.wheel_radius, 0.054)
        self.assertEqual(sorted(tuple(round(v, 3) for v in m) for m in p.modules),
                         [(-0.21, -0.21), (-0.21, 0.21), (0.21, -0.21), (0.21, 0.21)])

    def test_profile_geometry_really_switches_scene(self):
        p = load_robot_profile()
        alt = dataclasses.replace(p, wheel_radius=0.085,
                                  modules=[(0.25, 0.20), (0.25, -0.20), (-0.25, 0.20), (-0.25, -0.20)])
        m0 = mj.MjModel.from_xml_string(scene(p))
        m1 = mj.MjModel.from_xml_string(scene(alt))
        # 球形轮 geom 的半径应随 profile 改变
        sizes0 = sorted(round(float(m0.geom_size[i][0]), 4) for i in range(m0.ngeom)
                        if m0.geom_type[i] == mj.mjtGeom.mjGEOM_SPHERE)
        sizes1 = sorted(round(float(m1.geom_size[i][0]), 4) for i in range(m1.ngeom)
                        if m1.geom_type[i] == mj.mjtGeom.mjGEOM_SPHERE)
        self.assertNotEqual(sizes0, sizes1)
        self.assertEqual(sizes1[-1], 0.085)

    def test_fourwheel_smoke_with_profile(self):
        p = load_robot_profile()
        m = mj.MjModel.from_xml_string(scene(p))
        d = mj.MjData(m)
        spawn_at_ramp_bottom(d)
        mj.mj_step(m, d, nstep=50)
        x0 = float(d.qpos[0])
        for _ in range(200):
            drive(d, (0.2, 0.0, 0.0), p)
            mj.mj_step(m, d)
        self.assertGreater(float(d.qpos[0]) - x0, 0.02)



if __name__ == "__main__":
    unittest.main()
