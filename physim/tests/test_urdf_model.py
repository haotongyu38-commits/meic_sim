# -*- coding: utf-8 -*-
"""P07 新：用户 Nuwa-R1-V4.zip 的四舵轮 URDF / profile（不再有 Go2）。"""
import json
import os
import sys
import unittest
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = Path(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, str(ROOT))

from physim import urdf_check  # noqa: E402
from physim.robot_profile import load_robot_profile  # noqa: E402


class UranV4ModelTest(unittest.TestCase):
    def test_urdf_from_zip_passes_structural_check(self):
        rep = urdf_check.check()
        self.assertTrue(rep["valid"], rep.get("errors"))
        self.assertEqual(rep["joints"]["steer"], 4)
        self.assertEqual(rep["joints"]["wheel"], 4)
        self.assertEqual(rep["joints"]["lift"], 1)
        self.assertEqual(rep["joints"]["reach"], 1)
        self.assertEqual(rep["joints"]["jaw"], 2)
        self.assertEqual(rep["wheel_radius_m"], [0.054])
        self.assertEqual([list(x) for x in rep["module_positions"]], [[-0.21, -0.21], [-0.21, 0.21], [0.21, -0.21], [0.21, 0.21]])
        self.assertEqual(rep["tcp_zero_xyz_m"], [0.065, 0.0, 0.124])
        self.assertAlmostEqual(rep["total_mass_kg_estimated"], 37.90, places=3)
        self.assertTrue(rep["inertia_positive"])
        self.assertEqual(rep["missing_meshes"], [])
        self.assertEqual(rep["source"], "illustrative_from_vehicle_js")

    def test_profile_is_the_zip_model_not_parametric_or_go2(self):
        p = load_robot_profile()
        self.assertEqual(p.robot_id, "br_nuwa_v4_zip")
        self.assertEqual(p.drive, "four_swerve")
        self.assertEqual(p.urdf, "robots/br_nuwa_v4.urdf")
        self.assertEqual(p.status, "illustrative_from_vehicle_js")
        self.assertAlmostEqual(p.wheel_radius, 0.054)
        self.assertEqual(len(p.modules), 4)
        text = (ROOT / "config/robot.profile.yaml").read_text(encoding="utf-8").lower()
        self.assertNotIn("go2", text)
        self.assertNotIn("go2", (ROOT / "robots/br_nuwa_v4.urdf").read_text(encoding="utf-8").lower())

    def test_provenance_matches_the_user_zip_and_vehicle_js(self):
        d = json.loads((ROOT / "models/nuwa_r1_v4/derived_model.json").read_text())
        self.assertEqual(d["provenance"]["vehicle_js_sha256"],
                         "9991154e2a20fdc2d4965c872b34272ddb1872ca5ff54b1f1b418de69bc5f158")
        self.assertEqual(d["provenance"]["zip_sha256_expected"],
                         "17500177f2789634636a4fe5cb9b904153aead983861a95d67396bf175d436ee")
        self.assertIn("illustrative_from_vehicle_js", d["provenance"]["source_status"])
        # mechanism limits from vehicle.js
        self.assertAlmostEqual(d["lift_min_m"], 0.245)
        self.assertAlmostEqual(d["lift_max_m"], 1.06)
        self.assertAlmostEqual(d["reach_max_m"], 0.586)
        self.assertAlmostEqual(d["jaw_span_max_m"], 0.175)
        self.assertEqual(d["br_cargo_slots"], 2)

    def test_default_scene_uses_zip_geometry(self):
        import mujoco as mj
        from physim.full_field import scene
        m = mj.MjModel.from_xml_string(scene())
        # 4 sphere wheels with radius 0.054 and module spacing 0.21 (from zip)
        spheres = [i for i in range(m.ngeom) if m.geom_type[i] == mj.mjtGeom.mjGEOM_SPHERE]
        self.assertEqual(len(spheres), 4)
        for i in spheres:
            self.assertAlmostEqual(float(m.geom_size[i][0]), 0.054)


if __name__ == "__main__":
    unittest.main()


class RealVehicleMeshVisuals(unittest.TestCase):
    def test_urdf_uses_the_vehicle_js_mesh_visuals(self):
        import json
        manifest = json.loads((ROOT / "models/nuwa_r1_v4/mesh_manifest.json").read_text())
        links = manifest["links"]
        self.assertEqual(len(links), 9)
        groups = [g for ld in links.values() for g in ld["groups"]]
        self.assertEqual(len(groups), 56)
        self.assertGreater(sum(g["triangles"] for g in groups), 10000)
        text = (ROOT / "robots/br_nuwa_v4.urdf").read_text()
        self.assertGreaterEqual(text.count("<mesh filename="), 56)
        self.assertIn("base_link_111925.obj", text)
        self.assertIn("steer_front_left_link_", text)
        self.assertIn("wheel_front_left_link_", text)
        self.assertIn('<material name="c_', text)
        for g in groups:
            self.assertTrue((ROOT / g["mesh"]).is_file(), g["mesh"])
        # every group has a non-black color and the palette matches the zip car
        cols = {g["color_hex"] for g in groups}
        self.assertIn("ea2539", cols)  # red body paint
        self.assertIn("f3f7fd", cols)  # white labels
        self.assertIn("c4d0db", cols)  # alloy
        self.assertIn("1a202a", cols)  # tyres

    def test_mesh_preview_builds_a_mujoco_model_from_manifest(self):
        from scripts.render_urdf_mesh_preview import build_preview_xml
        import mujoco as mj
        xml = build_preview_xml()
        m = mj.MjModel.from_xml_string(xml)
        self.assertGreaterEqual(m.nmesh, 56)
        self.assertGreaterEqual(m.nlight, 1)
        self.assertGreater(m.ngeom, 50)
