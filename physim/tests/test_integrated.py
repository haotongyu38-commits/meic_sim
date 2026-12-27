# -*- coding: utf-8 -*-
"""单进程全链路闭环：决策/导航控制器 → MEIC v2 串口 → 虚拟 MCU → 四舵轮底盘 → 传感器。"""
import os
import sys
import unittest

ROOT = "/data/workspace/meic_sim"
sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/physim")
sys.path.insert(0, "/data/workspace/meic_livo/ros/meic_livo")

from physim.integrated_loop import run_integrated  # noqa: E402


@unittest.skipIf(os.environ.get("MEIC_SKIP_PHYSICS") == "1", "physics disabled")
class IntegratedLoop(unittest.TestCase):
    def test_ramp_controller_serial_mcu_chassis(self):
        r = run_integrated(seed=7)
        self.assertEqual(r["outcome"], "DONE", r)
        # 到达 L1：x 越过坡道顶（3.5），底盘高度 ≈ 0.6 + 轮基座 0.12
        self.assertGreater(r["x"], 3.5, "应越过坡道顶")
        self.assertGreater(r["base_z"], 0.68, "应在 L1 上（z≈0.72）")


if __name__ == "__main__":
    unittest.main()
