# -*- coding: utf-8 -*-
"""虚拟 MCU（MEIC v2）→ 四舵轮物理闭环：DRIVE 驱动、STOP 驻停、禁用驱动不动。

P02 后的闭环只允许 VirtualMCU 的输出队列进入 drive()，不再重新解释上位机 command。
"""
import os
import sys
import unittest

import mujoco as mj

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "physim"))
sys.path.insert(0, os.path.join(ROOT, "meic_livo/ros/meic_livo"))

from physim.full_field import scene, drive, spawn_at_ramp_bottom, DT  # noqa: E402
from physim.mcu import VirtualMCU, Flag  # noqa: E402
from meic_livo.protocol import Drive, Link, Decoder  # noqa: E402


def _host_stop_sync(mcu, link, t0):
    """Run STOP handshakes until the MCU accepts and READY goes high."""
    link.issue(Drive(), t0)
    # In this test the host frame is fed directly; only READY state matters.
    return mcu.bits


@unittest.skipIf(os.environ.get("MEIC_SKIP_PHYSICS") == "1", "physics disabled")
class McuDrivesFourWheel(unittest.TestCase):
    def test_drive_stop_and_disabled_drive(self):
        m = mj.MjModel.from_xml_string(scene())
        d = mj.MjData(m)
        spawn_at_ramp_bottom(d)
        mj.mj_step(m, d, nstep=200)
        mcu = VirtualMCU()
        # 未经 STOP 对时，DRIVE 不产生输出（READY 低）
        mcu.feed(Drive(0.3, 0.0, Flag.DRIVE).wire(1), now=0.0)
        drive(d, mcu.last_cmd)
        x0 = float(d.qpos[0])
        for _ in range(400):
            drive(d, mcu.last_cmd)
            mj.mj_step(m, d)
        self.assertLess(abs(float(d.qpos[0]) - x0), 0.005, "READY 低时不得移动")
        # STOP 对时 → READY；随后 DRIVE 才允许通过唯一 MCU 出口
        mcu.feed(Drive().wire(2), now=0.0)
        mcu.feed(Drive(0.30, 0.0, Flag.DRIVE).wire(3), now=0.0)
        self.assertEqual(mcu.last_cmd[0], 0.30)
        x0 = float(d.qpos[0])
        for _ in range(400):
            drive(d, mcu.last_cmd)
            mj.mj_step(m, d)
        self.assertGreater(float(d.qpos[0]) - x0, 0.05, "DRIVE 应通过 MCU 输出驱动车体前进")
        # STOP → 输出归零
        mcu.feed(Drive().wire(4), now=1.01)
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))
        drive(d, mcu.last_cmd)
        for _ in range(200):
            drive(d, mcu.last_cmd)
            mj.mj_step(m, d)
        # 原地转向命令通过 MCU 输出角速度
        mcu.feed(Drive(flag=Flag.TURN_LEFT).wire(5), now=2.01)
        self.assertGreater(mcu.last_cmd[2], 0.0)
        mcu.feed(Drive().wire(6), now=2.02)

    def test_sink_only_gets_mcu_output(self):
        seen = []
        mcu = VirtualMCU(sim_cmd_sink=lambda flag, cmd: seen.append((int(flag), tuple(cmd))))
        mcu.feed(Drive().wire(1))
        mcu.feed(Drive(0.2, -0.05, Flag.DRIVE).wire(2))
        self.assertEqual(seen[-1], (int(Flag.DRIVE), (0.2, -0.05, 0.0)))
        mcu.tick(0.12)
        self.assertEqual(seen[-1], (int(Flag.STOP), (0.0, 0.0, 0.0)))


if __name__ == "__main__":
    unittest.main()
