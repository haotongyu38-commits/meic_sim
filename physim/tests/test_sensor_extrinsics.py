# -*- coding: utf-8 -*-
"""P08/P10：用户授权 provisional 外参 → URDF/MJCF/相机 一致性 + D455 RGB-D 检查。"""
import os
import sys
import unittest
from pathlib import Path

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = Path(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, str(ROOT))

from physim.sensor_extrinsics import (  # noqa: E402
    load_sensor_extrinsics, validate_sensor_extrinsics, rpy_matrix, camera_fovy_deg,
    camera_xyaxes,
)
from physim.d455 import render_d455, camera_config_for  # noqa: E402


class ExtrinsicsTest(unittest.TestCase):
    def test_config_is_explicitly_provisional_and_valid(self):
        ext = load_sensor_extrinsics()
        self.assertEqual(ext["status"], "provisional_user_authorized")
        self.assertEqual(ext["frame"], "base_link")
        self.assertEqual(validate_sensor_extrinsics(ext), [])
        # 单前置 D455：一个 optical frame，两个独立分辨率配置
        self.assertEqual(set(ext["cameras"]), {"d455_640x480", "d455_848x480"})
        for n in ("imu_link", "d455_optical_link", "mid360_link"):
            self.assertEqual(ext["frames"][n]["parent"], "base_link")
        self.assertEqual(ext["frames"]["d455_optical_link"]["xyz_m"], [0.3, 0.0, 0.18])
        self.assertEqual(ext["frames"]["mid360_link"]["xyz_m"], [0.255, 0.0, 0.20])
        self.assertEqual(ext["frames"]["imu_link"]["xyz_m"], [0.0, 0.0, 0.083])

    def test_d455_optical_frame_looks_body_forward(self):
        ext = load_sensor_extrinsics()
        R = rpy_matrix(ext["frames"]["d455_optical_link"]["rpy_rad"])
        fwd = np.array([R[i][2] for i in range(3)])
        right = np.array([R[i][0] for i in range(3)])
        down = np.array([R[i][1] for i in range(3)])
        np.testing.assert_allclose(fwd, [1, 0, 0], atol=1e-6)
        np.testing.assert_allclose(right, [0, -1, 0], atol=1e-6)
        np.testing.assert_allclose(down, [0, 0, -1], atol=1e-6)
        # MuJoCo camera y-axis is up (= -optical y)
        ax = [float(v) for v in camera_xyaxes(ext["frames"]["d455_optical_link"]).split()]
        np.testing.assert_allclose(ax[:3], [0, -1, 0], atol=1e-6)
        np.testing.assert_allclose(ax[3:], [0, 0, 1], atol=1e-6)

    def test_intrinsics_have_consistent_fovy_and_are_centred(self):
        ext = load_sensor_extrinsics()
        for n, c in ext["cameras"].items():
            self.assertAlmostEqual(camera_fovy_deg(c), 64.0108, places=3)
            self.assertEqual(c["cx"], c["width"] / 2)
            self.assertEqual(c["cy"], c["height"] / 2)
            self.assertAlmostEqual(c["fx"], c["fy"])
            self.assertEqual(c["hz"], 30)

    def test_urdf_sensor_frames_equal_extrinsics(self):
        from physim import urdf_check
        rep = urdf_check.check()
        self.assertTrue(rep["valid"], rep.get("errors"))
        self.assertEqual(rep["joints"]["sensor_fixed"], 3)
        self.assertEqual(rep["sensor_extrinsics_status"], "provisional_user_authorized")
        ext = load_sensor_extrinsics()
        for n, f in ext["frames"].items():
            got = rep["sensor_extrinsics"][n]
            self.assertAlmostEqual(got["xyz_m"][0], f["xyz_m"][0])
            self.assertAlmostEqual(got["xyz_m"][1], f["xyz_m"][1])
            self.assertAlmostEqual(got["xyz_m"][2], f["xyz_m"][2])

    def test_mujoco_scene_has_same_camera_and_site_pose(self):
        import mujoco as mj
        from physim.full_field import scene, spawn_at_ramp_bottom
        ext = load_sensor_extrinsics()
        m = mj.MjModel.from_xml_string(scene())
        d = mj.MjData(m)
        spawn_at_ramp_bottom(d)
        mj.mj_forward(m, d)
        base = d.xpos[mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "base")]
        ci = mj.mj_name2id(m, mj.mjtObj.mjOBJ_CAMERA, "d455_color")
        self.assertGreaterEqual(ci, 0)
        np.testing.assert_allclose(d.cam_xpos[ci],
                                   base + np.array(ext["frames"]["d455_optical_link"]["xyz_m"]), atol=1e-6)
        # camera local -z is forward; it must equal body +x
        cm = d.cam_xmat[ci].reshape(3, 3)
        np.testing.assert_allclose(-cm[:, 2], [1, 0, 0], atol=1e-6)
        self.assertAlmostEqual(float(m.cam_fovy[ci]), camera_fovy_deg(ext["cameras"]["d455_640x480"]), places=2)
        for site_name, frame in (("imu", "imu_link"), ("lidar_link", "mid360_link")):
            sid = mj.mj_name2id(m, mj.mjtObj.mjOBJ_SITE, site_name)
            self.assertGreaterEqual(sid, 0)
            np.testing.assert_allclose(d.site_xpos[sid], base + np.array(ext["frames"][frame]["xyz_m"]), atol=1e-6)

    def test_d455_rgbd_both_modes_and_known_depth(self):
        import mujoco as mj
        from physim.full_field import scene, spawn_at_ramp_bottom
        ext = load_sensor_extrinsics()
        xml = scene()
        # 相机在 world x=-0.2；把目标 box 前表面放在 x=.68 → 沿光轴距离 .88 m。
        xml = xml.replace("</worldbody>",
                          '<body name="d455_test_target" pos="0.8 0 0.30">'
                          '<geom type="box" size="0.12 0.12 0.12" contype="0" conaffinity="0" rgba="0.8 0.2 0.2 1"/>'
                          '</body></worldbody>')
        m = mj.MjModel.from_xml_string(xml)
        d = mj.MjData(m)
        spawn_at_ramp_bottom(d)
        mj.mj_forward(m, d)
        for w, h in ((640, 480), (848, 480)):
            r = render_d455(m, d, width=w, height=h, ext=ext)
            self.assertEqual(r["rgb"].shape, (h, w, 3))
            self.assertEqual(r["depth_m"].shape, (h, w))
            self.assertEqual(r["frame"], "d455_optical_link")
            self.assertEqual(int(r["valid"].sum()) > 0, True)
            self.assertTrue(np.isnan(r["depth_m"][~r["valid"]]).all(), "无效深度必须标 NaN")
            cy, cx = int(r["cy"]), int(r["cx"])
            patch = r["depth_m"][cy - 8:cy + 8, cx - 8:cx + 8]
            self.assertAlmostEqual(float(np.nanmedian(patch)), 0.88, places=2,
                                   msg=f"{w}x{h} center depth={np.nanmedian(patch)}")
            self.assertGreater(float(r["rgb"].max()), 0, "RGB 不应全黑")
            self.assertGreater(float(r["fx"]), 0)


if __name__ == "__main__":
    unittest.main()
