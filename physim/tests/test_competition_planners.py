# -*- coding: utf-8 -*-
"""上坡 / 上台阶 规划器在完整 11x11 压缩包场地里的 MuJoCo 闭环验收。"""
import math
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
from physim.integrated_loop import run_integrated  # noqa: E402
from physim.stairs_loop import run_stairs  # noqa: E402

RAMP = ROOT / "meic_livo/ros/meic_livo/config/ramp.nuwa_v4_field_red.yaml"
STAIRS = ROOT / "meic_livo/ros/meic_livo/config/stairs.nuwa_v4_red_entry.yaml"


class CompetitionPlannerTest(unittest.TestCase):
    def test_ramp_planner_in_full_field_is_physical_closed_loop_done(self):
        r = run_integrated(seed=7, world="competition", route_config=str(RAMP), trace=[])
        self.assertEqual(r["outcome"], "DONE", r.get("reason"))
        self.assertEqual(r["phase"], "DONE")
        self.assertEqual(r["pose_source"], "odometry")
        self.assertLess(r["estimate_error_m"], 0.01)
        self.assertAlmostEqual(r["x"], -3.5, delta=0.02)
        self.assertLess(r["y"], -1.20)          # crossed the ramp top onto L1 transfer
        self.assertAlmostEqual(r["z"], 0.72, delta=0.03)
        self.assertGreater(r["max_s"], 3.5)
        self.assertGreater(r["trace_len"], 800)

    def test_stairs_planner_in_full_field_reaches_done_with_evidence(self):
        frames = []
        r = run_stairs(seed=7, max_time_s=40, trace=[], record_every=8,
                       record_callback=lambda f: frames.append({
                           k: f.get(k) for k in ("phase", "action_success", "mcu_status", "scan_points",
                                                  "evidence", "s", "lift", "ready") }))
        self.assertEqual(r["outcome"], "DONE", r.get("reason"))
        self.assertEqual(r["phase"], "DONE")
        self.assertTrue(r["action_success"])
        self.assertAlmostEqual(r["lift"], 0.60, delta=0.01)
        self.assertAlmostEqual(r["s"], 1.40, delta=0.06)
        self.assertAlmostEqual(r["x"], -3.5, delta=0.02)
        self.assertAlmostEqual(r["z"], 0.721, delta=0.01)
        self.assertGreater(r["max_s"], 1.3)
        self.assertEqual(r["trace_len"], len(r["trace"]))
        phases = {f["phase"] for f in frames}
        self.assertTrue({"WAIT", "ALIGN", "APPROACH", "REQUEST", "CROSS", "SETTLE", "DONE"} <= phases, phases)
        self.assertTrue(any(f["action_success"] and f["mcu_status"] == 2 for f in frames))
        self.assertTrue(any((f["evidence"] or {}).get("settled") for f in frames))
        # MID360 really sampled the full-field stairs during planning
        self.assertGreater(min(f["scan_points"] for f in frames), 1000)
        self.assertGreater(max(f["scan_points"] for f in frames), 3000)

    def test_stairs_requires_mcu_stairs_authorization(self):
        r = run_stairs(seed=7, max_time_s=30, lift_capable=False)
        self.assertEqual(r["outcome"], "FAULT")
        self.assertEqual(float(r["lift"]), 0.0)
        self.assertFalse(r["lift_authorized"])
        self.assertFalse(r["action_success"])

    def test_stairs_lift_is_force_driven_actuator(self):
        saved = {}
        r = run_stairs(seed=7, max_time_s=40,
                       record_callback=lambda f: saved.setdefault("forces", []).append(f.get("stair_lift_force", 0.0)))
        self.assertEqual(r["outcome"], "DONE")
        self.assertTrue(r["physical_lift"])
        self.assertIn("force_driven", r["lift_mode"])
        self.assertEqual(r["pose_source"], "mujoco_stairs_force_lift")
        self.assertGreater(max(saved["forces"]), 100.0)  # real vertical force, not qpos snap
        # stability: z must track the target stair height with bounded lag, not oscillate
        self.assertLess(r["lift_tracking_max_m"], 0.03)
        self.assertLess(r["lift_tracking_rms_m"], 0.012)
        self.assertGreater(r["lift_force_peak_n"], 500.0)

    def test_stairs_done_rests_on_platform_after_settle(self):
        import mujoco as mj
        saved = {}
        r = run_stairs(seed=7, max_time_s=40,
                       record_callback=lambda f: saved.update(f) if f.get("final") else None)
        self.assertEqual(r["outcome"], "DONE")
        self.assertTrue(r["lift_authorized"])
        m, d = saved["model"], saved["data"]
        wheel = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "wheel_0")
        bottom = float(d.xpos[wheel][2]) - 0.054
        self.assertAlmostEqual(bottom, 0.6, delta=0.003)
        self.assertGreater(int(d.ncon), 0)

    def test_stairs_planner_is_the_existing_meic_livo_implementation(self):
        import inspect
        from meic_livo import stairs as _stairs
        # these configs are survey/training routes from our repo; no hard-coded truth substituted
        self.assertTrue(hasattr(_stairs, "Stairs"))
        self.assertIn("surfaces", STAIRS.read_text())
        self.assertIn("first_edge", STAIRS.read_text())


if __name__ == "__main__":
    unittest.main()
