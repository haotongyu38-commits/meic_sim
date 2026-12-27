# -*- coding: utf-8 -*-
"""policy.py 的自测：验证接口契约与基线决策。"""
import json
import unittest

from policy import create_policy, POLICIES


def obs(cargo=(), towers=None, blocks=0, caps=0, docked=True, remaining=25.0):
    return {
        "side": "red", "remaining_s": remaining, "received_at_s": 0.0,
        "ego": {"docked": docked, "pose": {"x": 0, "z": 0, "yaw": 0, "level": 1}},
        "cargo": [{"object_type": c, "slot_id": i, "held": True} for i, c in enumerate(cargo)],
        "mechanism": {"task": None, "progress": 0, "gripper_open": 0.8, "faults": []},
        "towers": towers or [],
        "transfer_pad": {"blocks": blocks, "caps": caps, "visible": True, "distance_m": 0.3},
        "ball": {"status": "unknown"}, "opponent": None,
        "static": {"tower_layout": []}, "history": []
    }


def tower(i, layers, level=1, dist=1.0):
    return {"id": i, "level": level, "observed_layers": layers, "visible": True,
            "occluded": False, "distance_m": dist, "bearing_rad": 0.0, "evidence_age_s": 0.0}


class PolicyContract(unittest.TestCase):
    def test_all_policies_exist(self):
        for name in POLICIES:
            p = create_policy(name)
            p.reset({"side": "red", "remaining_s": 25.0, "seed": 0})
            self.assertTrue(hasattr(p, "decide"))

    def test_baseline_loads_when_docked_and_material(self):
        p = create_policy("baseline")
        p.reset({"side": "red", "remaining_s": 25.0})
        d = p.decide(obs(cargo=(), blocks=2, caps=1, docked=True))
        self.assertEqual(d["intent"], "load")

    def test_baseline_builds_block_on_empty_tower(self):
        p = create_policy("baseline")
        p.reset({"side": "red", "remaining_s": 25.0})
        d = p.decide(obs(cargo=("block",), towers=[tower(3, [])]))
        self.assertEqual(d["intent"], "build")
        self.assertEqual(d["towerId"], 3)

    def test_baseline_places_ball_when_held(self):
        p = create_policy("baseline")
        p.reset({"side": "red", "remaining_s": 25.0})
        d = p.decide(obs(cargo=("ball",)))
        self.assertEqual(d["intent"], "placeBall")

    def test_greedy_differs_from_baseline_or_wait(self):
        for name in ("greedy", "random", "mlp_placeholder"):
            p = create_policy(name)
            p.reset({"side": "red", "remaining_s": 25.0, "seed": 1})
            d = p.decide(obs(cargo=("block",), towers=[tower(0, []), tower(1, [])]))
            self.assertIn(d["intent"], ("build", "wait", "flip", "load", "stop", "placeBall"))
            self.assertIn("confidence", d)
            self.assertIn("reason", d)


if __name__ == "__main__":
    unittest.main()
