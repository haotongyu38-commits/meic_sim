# -*- coding: utf-8 -*-
"""单进程全链路闭环（P02/P09）：控制器→MEIC→MCU→四舵轮→传感器。

A9 回归：把 MCU 全部输入阻断时不能继续上坡/不能 DONE；起点无许可不产生位移。
另覆盖上/下行全丢、进坡后断链、坏 CRC、重复帧、MCU 输出固定为零、禁用轮组驱动。
"""
import os
import sys
import unittest
from unittest.mock import patch

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "physim"))

from physim.integrated_loop import run_integrated, VirtualMCU, drive as phys_drive  # noqa: E402


def _normal():
    return run_integrated(seed=7)


class IntegratedLoop(unittest.TestCase):
    def test_normal_seed7_is_done_with_physical_stop_idle(self):
        r = _normal()
        self.assertEqual(r["outcome"], "DONE", r)
        self.assertEqual(r["phase"], "DONE")
        self.assertGreater(r["x"], 3.5, "应越过坡道顶")
        self.assertGreater(r["base_z"], 0.68, "应在 L1 上（z≈0.72）")
        self.assertEqual(r["pose_source"], "odometry")
        self.assertLess(r["estimate_error_m"], 0.05, "proprioceptive 里程计误差应可量化且有限")
        self.assertGreater(r["trace_len"], 100)
        self.assertEqual(r["transport_stats"]["down_dropped"], 0)
        self.assertEqual(r["transport_stats"]["up_dropped"], 0)
        self.assertIsNone(r["last_reject"])

    def test_trace_has_seq_ack_task_time_mcu_output_and_measured_wheel_speed(self):
        r = run_integrated(seed=7, trace=[])
        tr = r["trace"]
        cyc = [x for x in tr if x.get("kind") == "cycle"]
        self.assertGreater(len(cyc), 50)
        for key in ("t", "phase", "ready", "link_task", "mcu_output", "control_seq",
                    "status_ack", "mcu_status_seq", "wheel_speeds", "evidence"):
            self.assertIn(key, cyc[0])
        # 至少有一帧实际驱动过（MCU 输出非零、轮速非零）
        self.assertTrue(any(abs(x["mcu_output"][0]) > 0.01 for x in cyc))
        self.assertTrue(any(any(abs(w) > 0.1 for w in x["wheel_speeds"]) for x in cyc))
        # 每一帧 MCU 输出都带时间与序号
        for x in cyc:
            self.assertIsInstance(x["t"], (int, float))
            self.assertIsInstance(x["control_seq"], int)
            self.assertIsInstance(x["mcu_status_seq"], int)

    def test_A9_blocking_all_mcu_input_stops_motion_and_never_done(self):
        with patch.object(VirtualMCU, "feed", return_value=[]) as blocked:
            r = _normal()
        self.assertGreater(blocked.call_count, 0, "故障注入没有命中")
        self.assertNotEqual(r["outcome"], "DONE", "阻断 MCU 输入后仍 DONE 是 A9 反例")
        self.assertLess(abs(r["x"] - (-0.5)), 0.005, "没有许可就不该产生位移")
        self.assertLess(abs(r["base_z"] - 0.12), 0.01)

    def test_start_down_link_lost_no_motion(self):
        r = run_integrated(seed=7, faults={"down": lambda i, t, d: None})
        self.assertNotEqual(r["outcome"], "DONE")
        self.assertLess(abs(r["x"] - (-0.5)), 0.005)
        self.assertEqual(r["transport_stats"]["down_dropped"], r["transport_stats"]["down_sent"])

    def test_start_up_link_lost_no_motion(self):
        r = run_integrated(seed=7, faults={"up": lambda i, t, d: None})
        self.assertNotEqual(r["outcome"], "DONE")
        self.assertLess(abs(r["x"] - (-0.5)), 0.005)
        self.assertEqual(r["transport_stats"]["up_dropped"], r["transport_stats"]["up_sent"])

    def test_cut_link_mid_ramp_halts_and_does_not_reach_top(self):
        normal = run_integrated(seed=7, trace=[])
        track = [x for x in normal["trace"] if x.get("kind") == "cycle" and x.get("phase") == "TRACK"]
        self.assertTrue(track)
        cut = track[0]["t"] + 2.0
        r = run_integrated(seed=7, faults={"down": lambda i, t, d: None if t >= cut else d})
        self.assertNotEqual(r["outcome"], "DONE")
        self.assertLess(r["max_truth_x"], 3.5, "断链后不应仍越顶")
        self.assertIsNotNone(r["fault_first_t"], "应记录故障发生时刻")
        self.assertIsNotNone(r["post_fault_travel_m"], "应记录实际驻停/后滑")
        self.assertLess(r["final_speed"], 0.08, "断链 + 超时后应实际停住")
        self.assertTrue(r["mcu_fault"] != 0 or r["outcome"] in ("FAULT", "TIMEOUT"))

    def test_single_corrupt_crc_frame_is_tolerated_by_next_frame(self):
        normal = run_integrated(seed=7, trace=[])
        sel = [x for x in normal["trace"] if x.get("kind") == "cycle"]
        self.assertGreater(len(sel), 10)

        hits = [0]

        def corrupt(i, t, d):
            if i == 20:
                hits[0] += 1
                b = bytearray(d)
                b[-1] ^= 0xFF
                return bytes(b)
            return d
        r = run_integrated(seed=7, faults={"down": corrupt})
        self.assertEqual(r["outcome"], "DONE", r)
        self.assertEqual(hits[0], 1)

    def test_duplicate_down_frames_do_not_restart_and_still_done(self):
        def dup2(i, t, d):
            return [d, d] if i < 200 else d
        r = run_integrated(seed=7, faults={"down": dup2})
        self.assertEqual(r["outcome"], "DONE", r)
        self.assertGreater(r["transport_stats"]["duplicates_injected"], 0)

    def test_mcu_output_fixed_zero_cannot_pass_ramp(self):
        def emit_zero(self, flag, cmd):
            self.last_cmd = (0.0, 0.0, 0.0)
        with patch.object(VirtualMCU, "_emit_output", emit_zero):
            r = _normal()
        self.assertNotEqual(r["outcome"], "DONE", "MCU 输出固定为零时不能因命令/真值判 DONE")
        self.assertLess(abs(r["x"] - (-0.5)), 0.005)

    def test_disabled_wheel_drive_cannot_move_or_pass(self):
        with patch("physim.integrated_loop.drive", lambda data, cmd, *a, **k: None):
            r = _normal()
        self.assertNotEqual(r["outcome"], "DONE")
        self.assertLess(abs(r["x"] - (-0.5)), 0.005)

    def test_delay_latency_still_done(self):
        r = run_integrated(seed=7, faults={"down_latency_s": 0.02, "up_latency_s": 0.02})
        self.assertEqual(r["outcome"], "DONE", r)

    def test_hard_odometry_error_is_finite(self):
        r = _normal()
        self.assertLess(abs(r["truth_xyz"][0] - r["estimate_xyz"][0]), 0.1)
        self.assertLess(abs(r["truth_xyz"][2] - r["estimate_xyz"][2]), 0.1)


if __name__ == "__main__":
    unittest.main()
