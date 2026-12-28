# -*- coding: utf-8 -*-
"""Scripted mechanism task: stock block grasp → lift → stack on tower7 → release → score."""
import unittest

from physim.grasp_place import run_grasp_place, tower_points
from physim.competition import load_scene_model


class GraspPlaceTest(unittest.TestCase):
    def test_grasp_lift_stack_release_and_tower_score(self):
        r = run_grasp_place()
        x0, y0, z0 = r['start_xyz']
        self.assertAlmostEqual(z0, 0.175, delta=0.02)
        # Real lift servo raises the block (weld keeps it in the closed jaws)
        self.assertGreater(r['lifted_xyz'][2], z0 + 0.20)
        # Released block rests on the blue 1-block tower7 at layer1 (center 1.125)
        x, y, z = r['final_xyz']
        self.assertLess(abs(x - 2.7), 0.05)
        self.assertLess(abs(y - 2.7), 0.05)
        self.assertAlmostEqual(z, 1.125, delta=0.04)
        self.assertFalse(r['weld_active_after'])
        # V4 tower placement scoring (layer1 red = 20 at level1) increases red by 20
        self.assertEqual(r['delta_tower_points']['red'], 20)
        self.assertEqual(r['delta_tower_points']['blue'], 0)
        self.assertEqual(r['tower_points_before']['points']['red'], 350)
        self.assertEqual(r['tower_points_after']['points']['red'], 370)
        self.assertEqual(r['tower_points_after']['layers']['7'], {0: 'blue', 1: 'red'})


if __name__ == '__main__':
    unittest.main()
