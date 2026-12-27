# -*- coding: utf-8 -*-
"""视觉导入集成测试：仿真相机图像 → R9 三模型 → 对照真值塔况。

严格区分：R9 模型只吃渲染图像（观测）；测试在事后对照 scenario 的真值塔层序。
"""
import os
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from physim.engine import PhysicalEngine  # noqa: E402

try:
    from vision.r9_inference import R9Vision, CLASS_NAMES  # noqa: E402
    _HAS_VISION = True
except Exception:
    _HAS_VISION = False


@unittest.skipUnless(_HAS_VISION and not os.environ.get("MEIC_SKIP_VISION") == "1",
                     "vision deps (torch/ultralytics) 未安装或已跳过")
class R9OnSimCamera(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.eng = PhysicalEngine(headless=True)
        # 塔 0（Nuwa -2.7, 2.7）放在 BR 相机正西，BR 相机朝西看它。
        cls.snap = {
            "towers": [{"level": 1, "parts": ["red", "red", "blue"]}] +
                      [{"level": 1, "parts": []} for _ in range(9)],
            "red": {"br": {"x": 0.5, "z": 2.7, "yaw": 0.0}, "tr": {"x": -5.15, "z": 5.15, "yaw": 0.0}},
            "blue": {"br": {"x": 0.5, "z": 2.7, "yaw": 0.0}, "tr": {"x": 5.15, "z": 5.15, "yaw": 0.0}},
        }
        cls.eng.reset_from_snapshot(cls.snap)
        cls.image_bgr = cls.eng.observe_camera()[:, :, ::-1].copy()
        cls.vision = R9Vision()

    @classmethod
    def tearDownClass(cls):
        try:
            cls.eng.sim.sock.close()
        except Exception:
            pass

    def test_detect_matches_ground_truth(self):
        # 真值：2 红大块 + 1 蓝塔顶（top200）
        boxes = [d for d in self.vision.detect_boxes(self.image_bgr) if d["confidence"] >= 0.5]
        classes = [d["class"] for d in boxes]
        self.assertIn("top200", classes, "应检测到塔顶 top200，实得 " + str(classes))
        self.assertGreaterEqual(classes.count("block350_red"), 1, "应检测到红色大块，实得 " + str(classes))

    def test_segment_produces_masks(self):
        masks = self.vision.segment_masks(self.image_bgr)
        self.assertGreaterEqual(len(masks), 1, "分割应至少产出 1 个掩膜")

    def test_pose_roi_returns_keypoints(self):
        masks = self.vision.segment_masks(self.image_bgr)
        # 找 top200 掩膜（塔顶），跑专用立方体姿态
        top = next((m for m in masks if m["class"] == "top200"), None)
        if top is None:
            top = masks[0] if masks else None
        self.assertIsNotNone(top)
        xy = self.vision.pose_roi(self.image_bgr, top["mask"])
        self.assertEqual(len(xy), 8, "立方体 8 关键点，实得 %d" % len(xy))


if __name__ == "__main__":
    unittest.main()
