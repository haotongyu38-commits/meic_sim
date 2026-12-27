# -*- coding: utf-8 -*-
"""1:1 全场地（地面+坡道+L1+L2+阶梯）+ 四舵轮：从地面爬上坡道。"""
import os
import sys
import unittest

import mujoco as mj

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from physim.full_field import scene, drive, spawn_at_ramp_bottom  # noqa: E402

MEIC = "/data/workspace/meic_livo/ros/meic_livo"
if MEIC not in sys.path:
    sys.path.insert(0, MEIC)


@unittest.skipIf(os.environ.get("MEIC_SKIP_PHYSICS") == "1", "physics disabled")
class FullFieldClimb(unittest.TestCase):
    def test_climb_ramp_from_ground(self):
        m = mj.MjModel.from_xml_string(scene())
        d = mj.MjData(m)
        spawn_at_ramp_bottom(d)
        mj.mj_step(m, d, nstep=200)
        x0, z0 = d.qpos[0], d.qpos[2]
        # 平地起步应贴地
        self.assertAlmostEqual(z0, 0.121, delta=0.01)
        for _ in range(round(10 / 0.0025)):
            drive(d, (0.32, 0.0, 0.0))
            mj.mj_step(m, d)
        # 前进 >1.5m 且爬升 >0.3m（坡道 3.5m 升 0.6m）
        self.assertGreater(d.qpos[0] - x0, 1.5, "四舵轮应前进 >1.5m")
        self.assertGreater(d.qpos[2] - z0, 0.30, "四舵轮应爬升 >0.3m")


if __name__ == "__main__":
    unittest.main()
