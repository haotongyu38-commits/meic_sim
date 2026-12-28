# -*- coding: utf-8 -*-
"""D455 RGB-D perception: rendered pixels+depth -> tower layers -> maxprofit -> MuJoCo flip."""
import unittest

import mujoco as mj

from physim.competition import load_scene_model
from physim.camera_perception import perceive_towers, build_camera_observation
from physim.grasp_place import run_camera_flip


class CameraPerceptionTest(unittest.TestCase):
    def test_d455_detects_tower2_layers(self):
        m = load_scene_model(); d = mj.MjData(m)
        d.qpos[:7] = [1.20, -2.70, .721, 1, 0, 0, 0]; d.qvel[:] = 0; mj.mj_forward(m, d)
        p = perceive_towers(m, d)
        t2 = p['towers'][2]
        self.assertTrue(t2['visible'])
        self.assertEqual(t2['layers'], ['blue', 'blue', 'blue'])
        self.assertGreater(t2['pixel_counts'][0][0], 1000)
        self.assertGreater(t2['pixel_counts'][2][2], 100)  # cap top half is blue
        obs, _ = build_camera_observation(m, d)
        self.assertEqual(obs['towers'][2]['observed_layers'], ['blue', 'blue', 'blue'])
        self.assertEqual(obs['towers'][2]['state'], 'visible')

    def test_camera_closed_loop_flip_changes_perceived_cap(self):
        r = run_camera_flip()
        self.assertEqual(r['action']['intent'], 'flip')
        self.assertEqual(int(r['action']['towerId']), 2)
        self.assertEqual(r['before_layers'], ['blue', 'blue', 'blue'])
        self.assertEqual(r['after_layers'], ['blue', 'blue', 'red'])  # D455 sees flipped cap
        self.assertTrue(r['drive_to']['reached']); self.assertTrue(r['drive_back']['reached'])
        self.assertEqual(r['v4_delta'], {'red': 40, 'blue': -40})
        self.assertEqual(r['obs_after']['towers'][2]['observed_layers'], ['blue', 'blue', 'red'])


if __name__ == '__main__':
    unittest.main()
