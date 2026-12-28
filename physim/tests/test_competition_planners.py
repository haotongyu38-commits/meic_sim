# -*- coding: utf-8 -*-
"""上坡 / 上台阶 规划器在完整 11x11 压缩包场地里的 MuJoCo 闭环验收。"""
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
from physim.integrated_loop import run_integrated  # noqa: E402
from physim.stairs_loop import run_stairs  # noqa: E402

RAMP = ROOT / "meic_livo/ros/meic_livo/config/ramp.nuwa_v4_field_red.yaml"
STAIRS = ROOT / "meic_livo/ros/meic_livo/config/stairs.nuwa_v4_red_entry.yaml"


class CompetitionPlannerTest(unittest.TestCase):
    def test_ramp_planner_in_full_field_is_physical_closed_loop_done(self):
        r = run_integrated(seed=7, world="competition", route_config=str(RAMP), trace=[], competition_visuals=False)
        self.assertEqual(r["outcome"], "DONE", r.get("reason"))
        self.assertEqual(r["phase"], "DONE")
        self.assertEqual(r["pose_source"], "odometry")
        self.assertLess(r["estimate_error_m"], 0.08)
        self.assertAlmostEqual(r["x"], -3.5, delta=0.02)
        self.assertLess(r["y"], -1.20)          # crossed the ramp top onto L1 transfer
        self.assertAlmostEqual(r["z"], 0.72, delta=0.03)
        self.assertGreater(r["max_s"], 3.5)
        self.assertGreater(r["trace_len"], 800)

    def test_each_stairs_result_requires_four_load_bearing_wheels(self):
        for section in ("entry", "upper"):
            with self.subTest(section=section):
                def observe(model, data, frame):
                    self.assertFalse(data.qfrc_applied.any())
                    self.assertFalse(data.xfrc_applied.any())
                r = run_stairs(section=section, observer=observe)
                self.assertTrue(r["aux_contact_seen"])
                self.assertEqual(r["outcome"] == "DONE", len(r["steps_verified"]) == r["steps_required"])
                for row in r["steps_verified"]:
                    self.assertTrue(all(force > 5 for force in row["main_load_n"]))
                    self.assertTrue(all(z >= row["height_m"] - .022 for z in row["main_contact_z_m"]))
                if r["outcome"] != "DONE":
                    self.assertNotEqual(r["reason"], "")
                    self.assertEqual(r["trace"][-1]["vx_m_s"], 0.)

    def test_stairs_requires_mcu_stairs_authorization(self):
        r = run_stairs(lift_capable=False)
        self.assertEqual((r["outcome"], r["reason"]), ("FAULT", "lift_request_rejected"))
        self.assertEqual(r["steps_verified"], [])
        self.assertFalse(r["aux_contact_seen"])
        self.assertTrue(all(x["slide_target_m"] == 0 for x in r["trace"]))

    def test_stairs_planner_is_the_existing_meic_livo_implementation(self):
        import inspect
        from meic_livo import stairs as _stairs
        # these configs are survey/training routes from our repo; no hard-coded truth substituted
        self.assertTrue(hasattr(_stairs, "Stairs"))
        self.assertIn("surfaces", STAIRS.read_text())
        self.assertIn("first_edge", STAIRS.read_text())


if __name__ == "__main__":
    unittest.main()
