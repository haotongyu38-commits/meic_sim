# -*- coding: utf-8 -*-
"""完整比赛场地 + 压缩包 BR 真实网格的 MuJoCo 场景/传感器测试。"""
import math
import unittest
from pathlib import Path

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
from physim.competition import scene, load_scene_model, spawn_base, module_names  # noqa: E402
from physim.d455 import render_d455  # noqa: E402
from physim.sensor_extrinsics import load_sensor_extrinsics  # noqa: E402


class CompetitionSceneTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = load_scene_model(spawn=(-3.5, -3.7, math.pi / 2))
        cls.d = mj.MjData(cls.m)
        spawn_base(cls.d, -3.5, -3.7, 0.121, math.pi / 2)
        mj.mj_forward(cls.m, cls.d)

    def test_full_field_geometry_and_real_mesh_robot_are_in_one_model(self):
        m = self.m
        # original web arena (101 material groups / 27k tris) + 4 original vehicles (4x15 qpos)
        self.assertEqual(m.nbody, 209)   # Separate carriage and wheel links for each auxiliary wheel
        self.assertEqual(m.ngeom, 586)
        self.assertEqual(m.nq, 299)      # 4 x 24 + 29 x 7 props
        self.assertEqual(m.nu, 68)
        self.assertEqual(m.njnt, 101)     # 4 free + 32 steer/wheel + 20 mech + 16 climb + 29 prop freejoints
        for side in ("left", "right"):
            carriage = m.body(f"climb_{side}_link").id
            self.assertEqual(int(m.body_parentid[m.body(f"climb_{side}_wheel_link").id]), carriage)
        for name in ("base", "module_0", "module_3", "wheel_0", "wheel_3",
                     "red_TR_base", "blue_TR_base", "blue_BR_base"):
            self.assertGreaterEqual(mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, name), 0, name)
        # all four web vehicle variants present at their match-start poses (qpos0)
        self.assertAlmostEqual(float(m.qpos0[24]), -5.15, places=4)   # red TR
        self.assertAlmostEqual(float(m.qpos0[48]), 5.15, places=4)    # blue TR
        self.assertAlmostEqual(float(m.qpos0[72]), 4.35, places=4)    # blue BR
        # field geometry actually present (red stairs + ramp + transfer + L1/L2)
        for gname in ("red_ground_step_1_solid_collision_0",
                      "red_ground_step_2_solid_collision_0",
                      "red_ground_step_3_solid_collision_0",
                      "red_transfer_solid_collision_0",
                      "red_ramp_solid_collision_0"):
            self.assertGreaterEqual(mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, gname), 0, gname)
        # original web arena: 7 canvas textures, 101 arena meshes + 4 ORIGINAL vehicles
        self.assertEqual(m.ntex, 7)
        self.assertEqual(m.nmesh, 411)
        self.assertEqual(m.ngeom, 586)
        self.assertGreaterEqual(mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, "arena_vis_000"), 0)
        # collision-only field geoms live in geomgroup 3 (hidden from renders by scene_option)
        gid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_GEOM, "red_ground_step_1_solid_collision_0")
        self.assertEqual(int(m.geom_group[gid]), 3)

    def test_lidar_imu_camera_share_the_same_base_and_clock(self):
        m, d = self.m, self.d
        ext = load_sensor_extrinsics()
        lidar = mj.mj_name2id(m, mj.mjtObj.mjOBJ_SITE, "lidar_link")
        imu = mj.mj_name2id(m, mj.mjtObj.mjOBJ_SITE, "imu")
        cam = mj.mj_name2id(m, mj.mjtObj.mjOBJ_CAMERA, "d455_color")
        self.assertGreaterEqual(lidar, 0)
        self.assertGreaterEqual(imu, 0)
        self.assertGreaterEqual(cam, 0)
        # site/camera extrinsics match config/sensor_extrinsics.yaml (provisional)
        xyz = ext["frames"]["mid360_link"]["xyz_m"]
        self.assertAlmostEqual(float(m.site_pos[lidar][2]), xyz[2], places=5)
        self.assertAlmostEqual(float(m.site_pos[lidar][1]), xyz[1], places=5)
        self.assertEqual(int(d.sensordata.shape[0]), 6)  # gyro 3 + accel 3
        self.assertEqual(int(m.nsensor), 2)

    def test_d455_renders_rgb_and_metric_depth(self):
        r = render_d455(self.m, self.d, width=640, height=480)
        self.assertEqual(r["rgb"].shape, (480, 640, 3))
        self.assertEqual(r["depth_m"].shape, (480, 640))
        self.assertGreater(int(r["valid"].sum()), 20000)
        v = r["depth_m"][r["valid"]]
        self.assertTrue(np.isfinite(v).all())
        self.assertGreaterEqual(float(v.min()), 0.05)
        self.assertLessEqual(float(v.max()), 8.0)
        self.assertEqual(r["aligned"], True)


if __name__ == "__main__":
    unittest.main()
