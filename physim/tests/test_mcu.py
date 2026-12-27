# -*- coding: utf-8 -*-
"""虚拟 MCU（复用 meic_livo MEIC v2）测试：权威测试向量 + 状态机 + 闭环。"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from physim.mcu import (  # noqa: E402
    VirtualMCU, Flag, encode, STATUS, CommandDecoder, IDLE, RUNNING, SUCCEEDED, READY, BRAKE_OK,
)


def hexs(b): return b.hex().upper()


class SerialDocVectors(unittest.TestCase):
    """对照 docs/SERIAL.md 的测试向量。"""

    def test_control_vectors(self):
        from meic_livo.protocol import Drive
        self.assertEqual(hexs(Drive().wire(42)),
                         "4D45494302010A002A000000000000000000000296CA")
        self.assertEqual(hexs(Drive(0.120, -0.030, Flag.DRIVE).wire(42)),
                         "4D45494302010A002A00000000007800E2FF0111CA35")
        self.assertEqual(hexs(Drive(flag=Flag.STAIRS).wire(42, 0x3039)),
                         "4D45494302010A002A0039300000000000000235D796")
        self.assertEqual(hexs(Drive(0.110, -0.005, Flag.STAIRS).wire(42, 0x3039, running=True)),
                         "4D45494302010A002A00393000006E00FBFF0239D1C6")

    def test_status_vector(self):
        self.assertEqual(hexs(encode(STATUS, 7, 0x39, RUNNING, 0x3039, 150, 2, 42, 0)),
                         "4D45494302810F00070039013930000096000000022A00000022AB")


class VirtualMCUTest(unittest.TestCase):
    def test_stop_sync_and_drive(self):
        cmds = []
        mcu = VirtualMCU(sim_cmd_sink=lambda flag, cmd: cmds.append((flag, cmd)))
        # STOP 同步
        mcu.feed(mcu.wire(__import__('meic_livo.protocol', fromlist=['Drive']).Drive()))
        self.assertEqual(cmds[-1], (Flag.STOP, (0.0, 0.0, 0.0)))
        # 平地行驶 +120/-30 mm/s
        D = __import__('meic_livo.protocol', fromlist=['Drive']).Drive
        mcu.feed(mcu.wire(D(0.120, -0.030, Flag.DRIVE)))
        self.assertEqual(cmds[-1], (Flag.DRIVE, (0.12, -0.03, 0.0)))

    def test_stairs_request_then_execute(self):
        mcu = VirtualMCU()
        D = __import__('meic_livo.protocol', fromlist=['Drive']).Drive
        # REQUEST（无 EXECUTE）→ RUNNING
        mcu.feed(mcu.wire(D(flag=Flag.STAIRS), task=0x3039, running=False))
        self.assertEqual(mcu.status, RUNNING)
        self.assertEqual(mcu.task, 0x3039)
        # EXECUTE → SUCCEEDED
        mcu.feed(mcu.wire(D(flag=Flag.STAIRS), task=0x3039, running=True))
        self.assertEqual(mcu.status, SUCCEEDED)
        # STOP 复位
        mcu.feed(mcu.wire(D()))
        self.assertEqual(mcu.status, IDLE)
        self.assertEqual(mcu.task, 0)

    def test_status_frame_echoes(self):
        mcu = VirtualMCU()
        D = __import__('meic_livo.protocol', fromlist=['Drive']).Drive
        frames = mcu.feed(mcu.wire(D(flag=Flag.STAIRS), task=0x3039))
        self.assertEqual(len(frames), 1)
        dec = __import__('meic_livo.protocol', fromlist=['Decoder']).Decoder()
        # 用 meic_livo 的 Decoder 解析回传 STATUS
        got = dec.feed(frames[0])
        self.assertEqual(len(got), 1)
        kind, seq, (bits, status, task, remaining, echo, ack, fault) = got[0]
        self.assertEqual(echo, int(Flag.STAIRS))
        self.assertEqual(task, 0x3039)


if __name__ == "__main__":
    unittest.main()
