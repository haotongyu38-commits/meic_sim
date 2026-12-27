# -*- coding: utf-8 -*-
"""P06 / A8 回归：网页逻辑 heightAt 与 MuJoCo 碰撞体必须来自同一份 field.yaml。"""
import json
import os
import shutil
import subprocess
import sys
import unittest
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = Path(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, str(ROOT))

from physim.field_config import load_field, active_profile, height_at  # noqa: E402
from physim.field_consistency import (  # noqa: E402
    compare_heights, edge_table, collision_mjc, ray_height,
)


class FieldConsistency(unittest.TestCase):
    def test_single_generated_field_matches_mujoco_collision(self):
        r = compare_heights()
        self.assertEqual(r["field_id"], "web_v4")
        self.assertEqual(r["status"], "inherited_unsanctioned")
        self.assertEqual(r["mismatch_count"], 0, json.dumps(r["mismatches"][:5], ensure_ascii=False))
        self.assertLessEqual(r["max_abs_delta_mm"], 5.0)

    def test_audit_counterexample_points_agree(self):
        g = active_profile()["geometry"]
        model, data = collision_mjc()
        # 审查脚本的 8 个点给的是 MuJoCo Y；web z = -Y。
        for x, y_mj in [(-3.5, -2.55), (-3.5, -2.25), (-3.5, -1.65), (-3.5, 1.0),
                        (-1.65, 0.0), (1.65, 0.0), (3.5, -2.55), (3.5, 1.0)]:
            z = -y_mj
            h, _ = ray_height(model, data, x, z)
            self.assertLessEqual(abs(h - height_at(x, z, g)), 0.005,
                                 msg=f"({x},{z}) JS={height_at(x, z, g)} XML={h}")

    def test_edges_are_real_and_positioned(self):
        rows = edge_table()
        # 入口三级 + 坡顶 + L2/L1 边界：至少能观察到每处 50mm 以上的跳变
        jumps = [abs((r["after_m"] or 0) - (r["before_m"] or 0)) for r in rows]
        self.assertGreaterEqual(sum(j > 0.05 for j in jumps), 6, rows)

    def test_legacy_profile_is_kept_separate_and_unsanctioned(self):
        cfg = load_field()
        for p in cfg["profiles"].values():
            self.assertEqual(p["status"], "inherited_unsanctioned")
            self.assertNotEqual(p["status"], "surveyed")
        model, data = collision_mjc(ROOT / "nuwa_robotics/mujoco/nuwa_go2_field.xml_field_baked.xml")
        legacy_h, _ = ray_height(model, data, -3.5, 2.55)
        active_h, _ = ray_height(*collision_mjc(), -3.5, 2.55)
        self.assertAlmostEqual(legacy_h, 0.0, places=3)
        self.assertAlmostEqual(active_h, 0.15, places=3)
        self.assertNotAlmostEqual(legacy_h, active_h, places=2)

    def test_js_generated_height_matches_python_profile(self):
        node = shutil.which("node")
        self.assertIsNotNone(node, "需要 node 才能验证生成的 JS heightAt")
        pts = [[-3.5, 2.55], [-3.5, 1.0], [-1.65, 0.0], [0.0, 0.0], [0.0, 2.7],
               [3.5, -2.7], [3.5, 2.1], [3.5, 1.3]]
        code = ("import {heightAt} from './Nuwa-R1/src/field.generated.js';"
                "console.log(JSON.stringify(" + json.dumps(pts) + ".map(p=>heightAt(p[0],p[1]))))")
        out = subprocess.run([node, "--input-type=module", "-e", code], cwd=ROOT,
                             capture_output=True, text=True, check=True).stdout
        got = json.loads(out)
        g = active_profile()["geometry"]
        for (x, z), value in zip(pts, got):
            self.assertAlmostEqual(value, height_at(x, z, g), places=5, msg=f"({x},{z})")


if __name__ == "__main__":
    unittest.main()
