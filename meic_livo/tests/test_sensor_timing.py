from types import SimpleNamespace
import unittest

import numpy as np
try:
    import cv2
except ImportError:
    cv2 = None

from meic_livo.project import rectilinear_pixels
from meic_livo.sensor_stats import SensorStats
from meic_livo.timing import rgb_candidate, seconds


def image(time):
    s, ns = divmod(round(time * 1e9), 10**9)
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=s, nanosec=ns)))


class SyncTests(unittest.TestCase):
    def test_waits_for_rgb_after_scan_then_uses_nearest_observation(self):
        before, after = image(4.976), image(5.007)
        self.assertIsNone(rgb_candidate([before], 5, 5.002, 0.025, 0.04))
        self.assertIsNone(rgb_candidate([before, after], 5, 5.002, 0.025, 0.04))
        self.assertIs(rgb_candidate([before, after], 5, 5.012, 0.025, 0.04), after)
        self.assertIs(rgb_candidate([before], 5, 5.07, 0.025, 0.04), before)

    def test_rejects_out_of_window_and_applies_calibration_once(self):
        late = image(5.049)
        self.assertIsNone(rgb_candidate([late], 5, 5.075, 0.025, 0.04))
        self.assertIs(rgb_candidate([late], 5, 5.075, 0.025, 0.04, -0.04), late)

    def test_30_hz_camera_and_20_hz_lidar_have_at_most_half_a_camera_period(self):
        rgb = [image(20.001 + i / 30) for i in range(90)]
        lidar = [20.013 + i / 20 for i in range(55)]
        for stamp in lidar:
            selected = rgb_candidate(rgb, stamp, stamp + 0.046, 0.025, 0.04)
            self.assertIsNotNone(selected)
            self.assertLessEqual(abs(seconds(selected.header.stamp) - stamp), 1 / 60 + 1e-8)

    def test_stats_show_rates_skew_and_zero_color_separately(self):
        stats = SensorStats(now=10.0)
        for _ in range(30):
            stats.count("rgb")
        stats.paired(-0.010, 0.02, 0.003, True)
        stats.paired(0.020, 0.04, 0.004, False)
        row = stats.report(now=11.0)
        self.assertEqual(row["hz"]["rgb"], 30.0)
        self.assertEqual(row["counts"]["paired"], 2)
        self.assertEqual(row["counts"]["colored"], 1)
        self.assertAlmostEqual(row["pair_signed_median_ms"], 5.0)
        self.assertAlmostEqual(row["pair_abs_max_ms"], 20.0)
        self.assertAlmostEqual(row["pair_abs_p95_ms"], 19.5)


class ProjectionTests(unittest.TestCase):
    def test_pinhole_principal_point(self):
        points = np.array([[1., 2., 4.], [0., 0., 1.]])
        k = np.array([[450., 0., 320.], [0., 455., 240.], [0., 0., 1.]])
        u, v = rectilinear_pixels(points, k, np.array([]))
        np.testing.assert_allclose(u, [432.5, 320.])
        np.testing.assert_allclose(v, [467.5, 240.])

    @unittest.skipIf(cv2 is None, "OpenCV not installed")
    def test_distortion_matches_opencv_for_all_fast_path_models(self):
        rng = np.random.default_rng(11)
        points = rng.uniform(-1, 1, (1000, 3))
        points[:, 2] += 2
        k = np.array([[450., 0., 320.], [0., 455., 240.], [0., 0., 1.]])
        d = np.array([0.13, -0.03, 0.004, -0.002, 0.006, 0.006, 0.002, 0.001])
        for count in (0, 4, 5, 8):
            actual = np.column_stack(rectilinear_pixels(points, k, d[:count]))
            expected, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), k, d[:count])
            np.testing.assert_allclose(actual, expected.reshape(-1, 2), atol=1e-10)
