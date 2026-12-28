# -*- coding: utf-8 -*-
"""NVWA b132 TowerState/EightTowerWorld 输出契约 -> meic_sim observation 桥接。"""
import unittest

from physim.nvwa_b132_bridge import observation_from_b132_world


class B132BridgeTest(unittest.TestCase):
    def test_b132_world_bridge(self):
        world = {
            "observed": [
                {"tower_id": 1, "site_id": 1, "layers_bottom_to_top": ["blue", "blue", "blue"],
                 "top_orientation": "BLUE_UP", "confidence": 0.92, "verified": True},
                {"tower_id": 2, "site_id": 2, "layers_bottom_to_top": ["red", "blue"],
                 "top_orientation": "MIXED", "confidence": 0.8, "verified": True},
                {"tower_id": 3, "site_id": 3, "layers_bottom_to_top": ["red", "red", "red"],
                 "top_orientation": "RED_UP", "confidence": 0.9, "verified": True},
            ],
            "observed_fresh": [True, True, False],
        }
        obs = observation_from_b132_world(world, id_map={"1": 2, "2": 6, "3": 5})
        by = {t["id"]: t for t in obs["towers"]}
        self.assertEqual(by[2]["observed_layers"], ["blue", "blue", "blue"])
        self.assertTrue(by[2]["visible"])
        self.assertEqual(by[6]["observed_layers"], ["red", "blue"])  # MIXED keeps layer colors
        self.assertFalse(by[5]["visible"])  # stale -> unknown, not a truth layer
        self.assertIsNone(by[5]["observed_layers"])

    def test_top_orientation_corrects_top_layer_owner(self):
        world = {"observed": [{"tower_id": 1, "site_id": 1,
                                "layers_bottom_to_top": ["blue", "blue", "blue"],
                                "top_orientation": "RED_UP", "confidence": .9, "verified": True}],
                 "observed_fresh": [True]}
        obs = observation_from_b132_world(world, id_map={"1": 2})
        t = next(t for t in obs["towers"] if t["id"] == 2)
        self.assertEqual(t["observed_layers"], ["blue", "blue", "red"])


if __name__ == "__main__":
    unittest.main()
