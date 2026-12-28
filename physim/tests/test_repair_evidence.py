"""Regressions for physical evidence and corrected ramp timing."""

import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

from physim import camera_perception, integrated_loop
from physim.field_consistency import collision_mjc, is_obstacle, ray_height
from physim.terrain_plan import plan_ramp_lane
from physim.wrist_contact import run_wrist_fixture


class EvidenceTest(unittest.TestCase):
    def test_gray_depth_cannot_be_classified_blue(self):
        model = mj.MjModel.from_xml_string('<mujoco><worldbody><camera name="d455_color" pos="0 0 1.8"/></worldbody></mujoco>')
        data = mj.MjData(model)
        mj.mj_forward(model, data)
        rgbd = {"rgb": np.full((8, 8, 3), 128, np.uint8), "depth_m": np.ones((8, 8)),
                "valid": np.ones((8, 8), bool), "cx": 4, "cy": 4, "fx": 200, "fy": 200, "camera": "d455_color"}
        with tempfile.TemporaryDirectory() as td:
            layout = Path(td) / "field.json"
            layout.write_text(json.dumps({"towers": [{"x": 0, "z": 0, "level": 1}]}))
            with patch.object(camera_perception, "ROOT_SNAP", layout), patch.object(
                    camera_perception, "render_d455", return_value=rgbd):
                tower = camera_perception.perceive_towers(model, data)["towers"][0]
        self.assertEqual(tower["pixel_counts"][0], [64, 0, 0])
        self.assertFalse(tower["visible"])
        self.assertIsNone(tower["layers"])

    def test_cap_flips_and_sets_down_with_real_contact(self):
        def assert_contact_only(model, data, _phase):
            self.assertEqual(model.neq, 0)
            self.assertFalse(data.qfrc_applied.any())
            self.assertFalse(data.xfrc_applied.any())
        r = run_wrist_fixture(observer=assert_contact_only)
        self.assertTrue(r["success"], r["reason"])
        self.assertGreater(r["rzz_start"], .9)
        self.assertLess(r["rzz_final"], -.9)
        self.assertGreater(min(s["holding_samples"] for s in r["stages"] if s["stage"] == "roll"), 0)

    def test_grade_break_is_supported_in_both_directions(self):
        model, data = collision_mjc()
        cfg = integrated_loop.ROOT / "meic_livo/ros/meic_livo/config/ramp.nuwa_v4_field_red.yaml"

        def height(x, y):
            z, name = ray_height(model, data, x, -y)
            return None if is_obstacle(name) else z

        for direction in ("up", "down"):
            route = integrated_loop.load_route(cfg, direction, training=True)
            path, _ = plan_ramp_lane(route, height)
            self.assertGreater(len(path), 50)
            self.assertLess(np.max(np.abs(np.asarray(path)[:, 0] + 3.5)), .05)
            with self.assertRaisesRegex(ValueError, "supported path"):
                plan_ramp_lane(route, lambda x, y: None if .6 < y < 1.4 else height(x, y))

    def test_scan_is_20_hz_and_old_idle_cannot_ack_final_stop(self):
        p = integrated_loop
        times = []
        clock = type(p.Ramp(p.load_route(p.CONFIG, "up", training=True)).terrain)
        observe = clock.observe

        def record(terrain, now, points):
            times.append(now)
            return observe(terrain, now, points)

        delays = {"down_latency_s": .02, "up_latency_s": .02}
        trace = []
        with patch.object(clock, "observe", record):
            r = p.run_integrated(trace=trace, faults=delays)
        self.assertEqual(r["outcome"], "DONE")
        self.assertAlmostEqual((len(times)-1)/(times[-1]-times[0]), 20.)
        cut = next(f["t"] for f in trace if f.get("note") == "stop_after_ramp_done")
        dropped = p.run_integrated(faults={**delays, "down": lambda i, t, data: None if t >= cut-1e-7 else data})
        self.assertGreater(dropped["transport_stats"]["down_dropped"], 0)
        self.assertEqual(dropped["outcome"], "UNCONFIRMED")
