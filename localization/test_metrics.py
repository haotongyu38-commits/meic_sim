# -*- coding: utf-8 -*-
"""P09 指标回归：位移模长相等但方向相反必须报错；无数据/短轨迹/重叠不足必须失败。"""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from localization.metrics import evaluate_trajectory, check_pair_contradiction  # noqa: E402


class MetricsTest(unittest.TestCase):
    def test_displacement_direction_contradiction_is_detected(self):
        out = check_pair_contradiction()
        self.assertTrue(out["valid"])
        self.assertAlmostEqual(out["displacement_magnitude_error_m"], 0.0, places=6)
        # 旧指标为 0 就误判无漂移；新指标必须明确报出大误差。
        self.assertGreater(out["ate_rmse_m"], 0.5)
        self.assertGreater(out["endpoint_error_m"], 1.0)
        self.assertGreater(out["rpe_translation_rms_m"], 1.0)

    def test_no_data_and_short_trajectory(self):
        a = evaluate_trajectory(np.zeros((1, 3)), np.zeros((1, 3)), [0.0])
        self.assertFalse(a["valid"])
        self.assertIn("no_data_or_length_mismatch", a["errors"])
        truth = np.array([[0, 0, 0], [0.1, 0, 0], [0.2, 0, 0]], float)
        b = evaluate_trajectory(truth, truth, [0.0, 1.0, 2.0], min_distance_m=1.0)
        self.assertFalse(b["valid"])
        self.assertIn("short_trajectory", b["errors"])

    def test_insufficient_time_overlap(self):
        est = np.array([[0, 0, 0], [1, 0, 0]], float)
        out = evaluate_trajectory(est, est, [0.0, 0.5], rpe_delta_s=1.0, min_duration_s=0.1)
        self.assertFalse(out["valid"])
        self.assertIn("insufficient_time_overlap", out["errors"])

    def test_ate_and_height_and_yaw(self):
        truth = np.array([[0, 0, 0], [1, 0, 0], [2, 0, 0]], float)
        est = truth + np.array([0.0, 0.1, 0.02])
        out = evaluate_trajectory(est, truth, [0, 1, 2], align="none",
                                  est_yaw=[0, 0.1, 0.2], truth_yaw=[0, 0, 0])
        self.assertTrue(out["valid"], out["errors"])
        self.assertAlmostEqual(out["ate_rmse_m"], np.hypot(0.1, 0.02), places=6)
        self.assertAlmostEqual(out["height_rmse_m"], 0.02, places=6)
        self.assertGreater(out["heading_rmse_rad"], 0.05)


if __name__ == "__main__":
    unittest.main()
