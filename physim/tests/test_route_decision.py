# -*- coding: utf-8 -*-
"""meic_livo.routes.Journey 入口选路/回退决策树 → 真实 MuJoCo 规划器执行。"""
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
from physim.route_decision import choose_entry, run_entry_decision  # noqa: E402


class RouteDecisionTest(unittest.TestCase):
    def test_capability_skips_stairs_when_lift_up_missing(self):
        d = choose_entry(policy="stairs_first", capability=False)
        self.assertEqual(d["selected"], "ramp")
        self.assertEqual(d["history"], [["entry_up", "ramp", "selected"]])
        self.assertEqual(d["phase"], "SEGMENT")
        self.assertFalse(d["fallback"])

    def test_policy_selection_ramp_and_stairs(self):
        a = choose_entry(policy="ramp_first")
        self.assertEqual(a["selected"], "ramp")
        self.assertEqual(a["phase"], "SEGMENT")
        b = choose_entry(policy="stairs_first")
        self.assertEqual(b["selected"], "stairs")
        self.assertEqual(b["phase"], "SEGMENT")

    def test_wait_cloud_timeout_falls_back_ramp_to_stairs(self):
        d = choose_entry(policy="ramp_first", fault_after_selection="cloud_timeout")
        self.assertEqual(d["selected"], "stairs")
        self.assertTrue(d["fallback"])
        self.assertEqual(d["history"], [["entry_up", "ramp", "selected"], ["entry_up", "stairs", "fallback"]])
        self.assertEqual(d["token"], 2)
        self.assertEqual(d["phase"], "SEGMENT")

    def test_journey_selected_planners_execute_done_in_mujoco(self):
        for kw in (dict(policy="ramp_first"), dict(policy="stairs_first"),
                   dict(policy="stairs_first", capability=False),
                   dict(policy="ramp_first", fault_after_selection="cloud_timeout")):
            r = run_entry_decision(seed=7, **kw)
            self.assertEqual(r["exec_outcome"], "DONE", (kw, r["exec_reason"], r["history"]))
            self.assertEqual(r["phase"], "SEGMENT", kw)
            self.assertEqual(r["exec_result"]["outcome"], "DONE")
        self.assertEqual(run_entry_decision(seed=7, policy="ramp_first",
                                            fault_after_selection="cloud_timeout")["selected"], "stairs")


if __name__ == "__main__":
    unittest.main()
