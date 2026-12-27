# -*- coding: utf-8 -*-
"""虚拟 MCU（MEIC v2）→ 物理仿真 闭环：DRIVE 帧驱动机器人前进。"""
import os
import sys
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from physim.engine import PhysicalEngine  # noqa: E402
from physim.mcu import VirtualMCU, Flag  # noqa: E402

MEIC = "/data/workspace/meic_livo/ros/meic_livo"
if MEIC not in sys.path:
    sys.path.insert(0, MEIC)
from meic_livo.protocol import Drive  # noqa: E402


@unittest.skipIf(os.environ.get("MEIC_SKIP_PHYSICS") == "1", "physics disabled")
class McuDrivesSim(unittest.TestCase):
    def test_drive_moves_br(self):
        eng = PhysicalEngine(headless=True)
        try:
            eng.sim.policy.pop("br", None)
            eng.sim.policy.pop("tr", None)

            def sink(flag, cmd):
                # cmd = (vx_m_s, vy_m_s, wz_rad_s)，映射到 nuwa 仿真的 cmd（非完整：只取前进+转向）
                eng.sim.cmd["br"] = np.asarray([cmd[0], 0.0, cmd[2]], dtype=float)
                eng.sim.last_cmd_time["br"] = time.monotonic()

            mcu = VirtualMCU(sim_cmd_sink=sink)
            q0 = eng.observe_br_pose()

            mcu.feed(mcu.wire(Drive(0.5, 0.0, Flag.DRIVE)))
            for _ in range(50):
                eng.sim._update_robot("br", 0.01)
            q1 = eng.observe_br_pose()
            self.assertGreater(q1["x"] - q0["x"], 0.1, "BR 应前进")

            # STOP 归零
            mcu.feed(mcu.wire(Drive()))
            self.assertEqual(eng.sim.cmd["br"][0], 0.0)
        finally:
            try:
                eng.sim.sock.close()
            except Exception:
                pass


if __name__ == "__main__":
    unittest.main()
