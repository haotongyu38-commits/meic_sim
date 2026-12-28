# -*- coding: utf-8 -*-
"""PB2025 omni PID pursuit (nvwa-pb2025-pb_omni_pid_pursuit_controller) 适配回归。"""
import math
import unittest

import mujoco as mj

from physim.competition import load_scene_model
from physim.grasp_place import drive_base_to_pb2025
from physim.pb2025_nav import PID, PB2025OmniPursuit


class PB2025NavTest(unittest.TestCase):
    def test_pid_clamps_and_has_integral(self):
        p = PID(0.05, 1.0, -1.0, 3.0, 0.3, 0.1)
        out = p.calculate(1.0, 0.0)
        self.assertAlmostEqual(out, 1.0)  # p=3 + i=.005 + d=6 -> clamp 1
        self.assertLessEqual(abs(p.calculate(-10.0, 0.0)), 1.0)

    def test_pb2025_controller_drives_on_l1(self):
        m = load_scene_model(); d = mj.MjData(m)
        d.qpos[:7] = [1.20, -2.70, .721, 1, 0, 0, 0]; d.qvel[:] = 0; mj.mj_forward(m, d)
        r = drive_base_to_pb2025(m, d, (2.18, -2.70), target_yaw=0.0)
        self.assertTrue(r['reached'], r)
        self.assertEqual(r['controller'], 'pb2025_omni_pid_pursuit')
        self.assertLess(r['dist_err'], 0.03)
        self.assertGreater(r['steps'], 100)
        self.assertLess(abs(r['yaw']), 0.06)


if __name__ == '__main__':
    unittest.main()
