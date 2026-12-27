# -*- coding: utf-8 -*-
"""物理引擎集成测试：复用 nuwa_robotics 的 MuJoCo 场景，验证残局落场 + 传感器。"""
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from physim.engine import PhysicalEngine, SCENE, TOWERS  # noqa: E402


def _sample_height(model, data, x, y):
    gg = np.zeros(6, dtype=np.uint8)
    gg[0] = 1
    p = np.array([x, y, 3.0])
    vec = np.array([0.0, 0.0, -1.0])
    d = mujoco.mj_ray(model, data, p, vec, gg, True, -1, None, None)
    return (3.0 - d) if d >= 0 else None


class ReusedScene(unittest.TestCase):
    """验证复用的 nuwa_go2_field.xml 具备规则场地的基本特征。"""

    @classmethod
    def setUpClass(cls):
        cls.model = mujoco.MjModel.from_xml_path(str(SCENE))
        cls.data = mujoco.MjData(cls.model)
        mujoco.mj_forward(cls.model, cls.data)

    def test_scene_loads_with_robots_and_sensors(self):
        self.assertGreater(self.model.nbody, 50)
        self.assertGreaterEqual(self.model.ncam, 1)
        self.assertIn("br_camera", [self.model.camera(i).name for i in range(self.model.ncam)])
        names = [self.model.sensor(i).name for i in range(self.model.nsensor)]
        self.assertIn("br_imu_lin_acc", names)
        self.assertIn("tr_imu_lin_acc", names)

    def test_l2_top_and_l1(self):
        # (0,0) 是中央五色石基座（高 1.6m），避开它测 L2 顶面 0.9 与 L1 0.6。
        self.assertAlmostEqual(_sample_height(self.model, self.data, 1.0, 0.0), 0.9, places=2)
        self.assertAlmostEqual(_sample_height(self.model, self.data, 2.0, 0.0), 0.6, places=2)
        self.assertAlmostEqual(_sample_height(self.model, self.data, 5.0, 5.0), 0.0, places=2)

    def test_tower_layout_is_rule_10(self):
        self.assertEqual(len(TOWERS), 10)


@unittest.skipIf(os.environ.get("MEIC_SKIP_PHYSICS") == "1", "physics disabled")
class EndgameReset(unittest.TestCase):
    def test_reset_and_observe(self):
        # 用一段最小 scenario（不依赖 node），验证落场 + 传感器输出。
        snap = {
            "format": "meic_sim.match.v1",
            "towers": [{"level": 1, "parts": ["red", "red"]} if i == 0 else {"level": 1, "parts": []}
                       for i in range(10)],
            "red": {"br": {"x": -2.1, "z": 0.5, "yaw": 1.57},
                    "tr": {"x": -5.15, "z": 5.15, "yaw": 0.0}},
            "blue": {"br": {"x": 2.1, "z": 0.5, "yaw": -1.57},
                     "tr": {"x": 5.15, "z": 5.15, "yaw": 0.0}},
        }
        eng = PhysicalEngine(headless=True)
        try:
            eng.reset_from_snapshot(snap)
            pose = eng.observe_br_pose()
            # 蓝队 BR（nuwa 的 br 机器人）应大致在 (2.1, 0.5)（Nuwa 坐标）
            self.assertAlmostEqual(pose["x"], 2.1, places=1)
            self.assertAlmostEqual(pose["z_nuwa"], 0.5, places=1)
            lidar = eng.observe_lidar("tr")
            self.assertGreater(len(lidar), 100)
            self.assertEqual(lidar.shape[1], 6)
            img = eng.observe_camera()
            self.assertEqual(img.shape, (480, 640, 3))
            imu = eng.observe_imu("br")
            self.assertEqual(imu["lin_acc"].shape, (3,))
        finally:
            try:
                eng.sim.sock.close()
            except Exception:
                pass


if __name__ == "__main__":
    unittest.main()
