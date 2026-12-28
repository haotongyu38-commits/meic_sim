# -*- coding: utf-8 -*-
"""Scripted mechanism task: stock block grasp → lift → stack on tower7 → release → score."""
import unittest

from physim.grasp_place import run_grasp_place, run_flip_cap, run_autonomous_flip, tower_points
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

    def test_wrist_roll_flips_cap_and_changes_ownership(self):
        r = run_flip_cap()
        # physical 180-degree wrist rotation reverses cap local +z
        self.assertAlmostEqual(r['rzz_start'], 1.0, delta=0.05)
        self.assertAlmostEqual(r['rzz_flipped'], -1.0, delta=0.05)
        self.assertAlmostEqual(r['rzz_final'], -1.0, delta=0.05)
        self.assertAlmostEqual(abs(r['wrist_angle']), 3.14159, delta=0.05)
        # cap rests on tower2 at layer2; lower blocks untouched
        x, y, z = r['final_xyz']
        self.assertLess(abs(x - 2.7), 0.05); self.assertLess(abs(y + 2.7), 0.05)
        self.assertAlmostEqual(z, 1.4, delta=0.04)
        self.assertFalse(r['weld_active_after'])
        self.assertAlmostEqual(r['top_block_final'][2], 1.123, delta=0.03)
        self.assertAlmostEqual(r['low_block_final'][2], 0.775, delta=0.03)
        # orientation-aware V4 tower score: blue full tower flips to red cap (+40 red, -40 blue)
        self.assertEqual(r['delta_tower_points']['red'], 40)
        self.assertEqual(r['delta_tower_points']['blue'], -40)
        self.assertEqual(r['tower_points_before']['points']['red'], 350)
        self.assertEqual(r['tower_points_after']['points']['red'], 390)
        self.assertEqual(r['tower_points_after']['layers']['2'], {0: 'blue', 1: 'blue', 2: 'red'})
        self.assertEqual(r['delta_full'], {'red': 1, 'blue': -1})

    def test_autonomous_l1_drive_target_select_and_wrist_flip(self):
        r = run_autonomous_flip()
        self.assertEqual(r['target']['name'], 'prop_tower_2_2_blue')
        # target came from the real Nuwa-R1 maxprofit JS tree over a MuJoCo-derived observation
        self.assertEqual(r['decision']['intent'], 'flip')
        self.assertEqual(int(r['decision']['towerId']), 2)
        self.assertTrue(r['drive']['reached'])
        self.assertLess(r['drive']['dist_err'], 0.03)
        self.assertGreater(r['drive']['sim_elapsed_s'], 1.0)
        self.assertLess(abs(r['achieved_xy'][0] - 2.16), 0.05)
        self.assertAlmostEqual(r['rzz_final'], -1.0, delta=0.05)
        self.assertLess(abs(r['final_cap_xyz'][2] - 1.4), 0.04)
        self.assertFalse(r['weld_active_after'])
        self.assertEqual(r['delta_tower_points']['red'], 40)
        self.assertEqual(r['delta_tower_points']['blue'], -40)


if __name__ == '__main__':
    unittest.main()
