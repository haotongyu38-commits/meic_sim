# -*- coding: utf-8 -*-
"""P08：30/20 Hz 采样来自同一个 400 Hz 仿真时钟，不靠整数步取整；暂停不补发。"""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)

from physim.sensor_clock import SensorClock  # noqa: E402


class SensorClockTest(unittest.TestCase):
    def run_1s(self, dt=0.0025, hz=400):
        clk = SensorClock({"image": 30, "lidar": 20, "imu": 200}, episode_id="ep-a", start_t=0.0)
        all_samples = []
        for i in range(int(round(1.0 / dt))):
            all_samples += clk.advance((i + 1) * dt)
        return clk, all_samples

    def test_exact_30_20_200_hz_over_one_second(self):
        clk, s = self.run_1s()
        for name, hz in (("image", 30), ("lidar", 20), ("imu", 200)):
            xs = [x for x in s if x.sensor == name]
            self.assertEqual(len(xs), hz, (name, len(xs)))
            self.assertEqual(len({x.frame_id for x in xs}), len(xs))
            # 采集时刻与理想采样时刻误差不超过一个物理步长
            for k, x in enumerate(xs, start=1):
                self.assertLessEqual(abs(x.capture_t - k / hz), 0.0025 + 1e-9)
            self.assertTrue(all(x.episode_id == "ep-a" for x in xs))
            self.assertEqual([x.frame_id for x in xs], list(range(1, hz + 1)))

    def test_no_burst_after_pause_and_no_stale_frames(self):
        clk = SensorClock({"image": 30}, episode_id="ep-a")
        clk.advance(0.10)
        clk.pause()
        before = len(clk.queue)
        for t in (0.11, 0.50, 1.00):
            self.assertEqual(clk.advance(t), [])
        self.assertEqual(len(clk.queue), before, "暂停不得产生新样本")
        clk.resume(1.01)
        self.assertEqual(clk.advance(1.01), [], "恢复瞬间不能补发旧帧")
        resumed = clk.advance(1.04)
        self.assertEqual(len(resumed), 1, "恢复后只在新的 deadline 采样一次")
        self.assertGreaterEqual(resumed[0].capture_t, 1.01)
        self.assertGreater(clk.dropped, 3)

    def test_reset_clears_frame_ids_and_old_episode(self):
        clk, s = self.run_1s()
        clk.reset("ep-b", 0.0)
        self.assertEqual(clk.queue, [])
        self.assertEqual(set(clk.frame_ids.values()), {0})
        s2 = clk.advance(1.0)
        self.assertTrue(s2 and all(x.episode_id == "ep-b" for x in s2))
        self.assertEqual(min(x.frame_id for x in s2), 1)
        self.assertNotIn("ep-a", {x.episode_id for x in clk.queue})

    def test_sample_times_use_accumulator_not_floor_step_count(self):
        # 0.0025 s 物理步长与 30 Hz 不同步：第 30 帧不能简单取每 13 步。
        clk, s = self.run_1s()
        im = sorted(x.capture_t for x in s if x.sensor == "image")
        self.assertAlmostEqual(im[0], 1 / 30, places=6)
        self.assertAlmostEqual(im[1], 2 / 30, places=6)
        self.assertNotEqual(im[4], 13 * 0.0025 * 5)  # 65 步不是 5 帧的理想时间

    def test_backwards_clock_rejected(self):
        clk = SensorClock({"image": 30})
        clk.advance(0.1)
        with self.assertRaises(ValueError):
            clk.advance(0.05)


if __name__ == "__main__":
    unittest.main()
