# -*- coding: utf-8 -*-
"""虚拟 MCU（复用内置 meic_livo 的 MEIC v2）：A6/A7 回归 + 握手/能力/超时/回绕。"""
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "physim"))

from physim.mcu import (  # noqa: E402
    VirtualMCU, Flag, encode, STATUS, CommandDecoder, IDLE, RUNNING, SUCCEEDED, FAILED,
    READY, BRAKE_OK, LIFT_UP_OK, LIFT_DOWN_OK,
)
from meic_livo.protocol import Drive, Decoder, Link, EXECUTE, REQUEST  # noqa: E402


def hexs(b): return b.hex().upper()


def decode_status(frame):
    got = Decoder().feed(frame)
    assert len(got) == 1, got
    _, seq, (bits, status, task, remaining, echo, ack, fault) = got[0]
    return dict(seq=seq, bits=bits, status=status, task=task, remaining=remaining,
                echo=echo, ack=ack, fault=fault)


class SerialDocVectors(unittest.TestCase):
    def test_control_vectors(self):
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


class HandshakeTest(unittest.TestCase):
    def test_A6_stop_status_sequence_increments_and_link_accepts_all(self):
        link = Link(0.15)
        mcu = VirtualMCU()
        seqs, accepted = [], []
        for i in range(3):
            t = 2 + i * 0.02
            frame = link.issue(Drive(), t)
            got = decode_status(mcu.feed(frame)[0])
            seqs.append(got["seq"])
            values = (got["bits"], got["status"], got["task"], got["remaining"],
                      got["echo"], got["ack"], got["fault"])
            accepted.append(link.accept(got["seq"], values, t) is not None)
        self.assertEqual(seqs, [0, 1, 2], "每次新 STATUS 的发送序号必须独立递增")
        self.assertEqual(accepted, [True, True, True], "连续 STOP 必须都被 Link 接受")

    def test_status_sequence_wraps_65535_to_0(self):
        mcu = VirtualMCU()
        mcu.feed(Drive().wire(1))  # STOP 对时
        mcu.status_seq = 0xFFFF
        a = decode_status(mcu.feed(Drive().wire(2))[0])
        b = decode_status(mcu.feed(Drive().wire(3))[0])
        self.assertEqual((a["seq"], b["seq"]), (0xFFFF, 0))
        self.assertEqual(a["ack"], 2)
        self.assertEqual(b["ack"], 3)

    def test_ready_low_to_high_only_after_stop(self):
        mcu = VirtualMCU()
        f = decode_status(mcu.feed(Drive(0.1, 0.0, Flag.DRIVE).wire(1))[0])
        self.assertEqual(f["bits"] & READY, 0, "STOP 对时前 READY 必须为低")
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0), "READY 低时不能产生有效驱动")
        self.assertEqual(mcu.status, IDLE)
        s = decode_status(mcu.feed(Drive().wire(2))[0])
        self.assertTrue(s["bits"] & READY)
        self.assertEqual(s["status"], IDLE)
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))
        # STOP 之后 DRIVE 才生效
        mcu.feed(Drive(0.12, -0.03, Flag.DRIVE).wire(3))
        self.assertEqual(mcu.last_cmd, (0.12, -0.03, 0.0))

    def test_ack_only_advances_for_accepted_control(self):
        mcu = VirtualMCU()
        mcu.feed(Drive().wire(10))
        good = decode_status(mcu.feed(Drive(0.1, 0, Flag.DRIVE).wire(11))[0])
        self.assertEqual(good["ack"], 11)
        # 重复/过期序号被 CommandDecoder 拒绝：不更新 ACK、不喂看门狗
        stale = mcu.feed(Drive(0.1, 0, Flag.DRIVE).wire(11))
        self.assertEqual(stale, [])
        self.assertEqual(mcu.ack, 11)
        # 坏 CRC 同样被拒
        frame = bytearray(Drive(0.1, 0, Flag.DRIVE).wire(12))
        frame[-1] ^= 0xFF
        self.assertEqual(mcu.feed(bytes(frame)), [])
        self.assertEqual(mcu.ack, 11)

    def test_drive_command_outputs_and_capabilities(self):
        mcu = VirtualMCU()
        mcu.feed(Drive().wire(1))
        # 默认虚拟 MCU 无升降能力（A7 起点）
        self.assertFalse(mcu.bits & LIFT_UP_OK)
        self.assertFalse(mcu.bits & LIFT_DOWN_OK)
        self.assertTrue(mcu.bits & BRAKE_OK)
        mcu.feed(Drive(0.12, -0.03, Flag.DRIVE).wire(2))
        self.assertEqual(mcu.last_cmd, (0.12, -0.03, 0.0))

    def test_A7_no_lift_capability_rejects_stairs_and_never_succeeds(self):
        mcu = VirtualMCU()  # 无升降能力
        mcu.feed(Drive().wire(1))  # STOP 对时
        req = mcu.feed(Drive(flag=Flag.STAIRS).wire(2, 42))
        st = decode_status(req[0])
        self.assertEqual(st["status"], FAILED)
        self.assertEqual(st["task"], 42)
        self.assertEqual(st["echo"], int(Flag.STAIRS))
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))
        # 即使发送 EXECUTE 也不成功、不产生前进速度
        mcu.feed(Drive(0.10, 0.0, Flag.STAIRS).wire(3, 42, True))
        self.assertNotEqual(mcu.status, SUCCEEDED)
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))

    def test_A7_capable_stairs_requires_request_then_execute_then_confirm(self):
        mcu = VirtualMCU(lift_up=True)
        mcu.feed(Drive().wire(1))
        # REQUEST 零速 → RUNNING
        st = decode_status(mcu.feed(Drive(flag=Flag.STAIRS).wire(2, 42))[0])
        self.assertEqual(st["status"], RUNNING)
        self.assertEqual(st["task"], 42)
        self.assertEqual(st["echo"], int(Flag.STAIRS))
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))
        self.assertFalse(mcu.confirm(1.0, 42, Flag.STAIRS, {}), "没有证据不能成功")
        # EXECUTE 第一帧不成功
        st = decode_status(mcu.feed(Drive(0.10, 0.0, Flag.STAIRS).wire(3, 42, True))[0])
        self.assertEqual(st["status"], RUNNING)
        self.assertNotEqual(mcu.status, SUCCEEDED)
        self.assertEqual(mcu.last_cmd[0], 0.10)
        # 证据不全也不成功
        self.assertFalse(mcu.confirm(1.1, 42, Flag.STAIRS, {"landed": True}))
        self.assertFalse(mcu.confirm(1.1, 42, Flag.STAIRS, {"landed": True, "past_edge": True}))
        # 三项证据齐全才 SUCCEEDED，且成功后输出归零
        ok = mcu.confirm(1.2, 42, Flag.STAIRS,
                         {"landed": True, "past_edge": True, "settled": True})
        self.assertTrue(ok)
        self.assertEqual(mcu.status, SUCCEEDED)
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))
        # 重复 EXECUTE 不能重新启动
        mcu.feed(Drive(0.10, 0.0, Flag.STAIRS).wire(4, 42, True))
        self.assertEqual(mcu.status, SUCCEEDED)
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))
        # STOP → IDLE，task=0；再请求同一任务号被拒（已结束任务记忆）
        st = decode_status(mcu.feed(Drive().wire(5))[0])
        self.assertEqual((st["status"], st["task"], st["echo"]), (IDLE, 0, 0))
        st = decode_status(mcu.feed(Drive(flag=Flag.STAIRS).wire(6, 42))[0])
        self.assertEqual(st["status"], FAILED)
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))

    def test_execute_without_request_is_rejected(self):
        mcu = VirtualMCU(lift_up=True)
        mcu.feed(Drive().wire(1))
        # 直接 EXECUTE 新任务号（没有 REQUEST）必须 FAILED；请求阶段必须零速。
        st = decode_status(mcu.feed(Drive(0.1, 0, Flag.STAIRS).wire(2, 77, True))[0])
        self.assertEqual(st["status"], FAILED)
        self.assertEqual(st["task"], 77)
        self.assertEqual(st["echo"], int(Flag.STAIRS))
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))

    def test_lift_down_needs_its_own_capability(self):
        mcu = VirtualMCU(lift_up=True, lift_down=False)
        mcu.feed(Drive().wire(1))
        st = decode_status(mcu.feed(Drive(flag=Flag.STAIRS_DOWN).wire(2, 9))[0])
        self.assertEqual(st["status"], FAILED)
        mcu2 = VirtualMCU(lift_down=True)
        mcu2.feed(Drive().wire(1))
        st2 = decode_status(mcu2.feed(Drive(flag=Flag.STAIRS_DOWN).wire(2, 9))[0])
        self.assertEqual(st2["status"], RUNNING)

    def test_acquire_requires_tool_and_holding_evidence(self):
        no_tool = VirtualMCU()
        no_tool.feed(Drive().wire(1))
        self.assertEqual(decode_status(no_tool.feed(Drive(flag=Flag.ACQUIRE).wire(2, 5))[0])["status"], FAILED)
        with_tool = VirtualMCU(tool=True)
        with_tool.feed(Drive().wire(1))
        self.assertEqual(decode_status(with_tool.feed(Drive(flag=Flag.ACQUIRE).wire(2, 5))[0])["status"], RUNNING)
        with_tool.feed(Drive(flag=Flag.ACQUIRE).wire(3, 5, True))
        self.assertFalse(with_tool.confirm(1.0, 5, Flag.ACQUIRE, {"holding": False}))
        self.assertTrue(with_tool.confirm(1.0, 5, Flag.ACQUIRE, {"holding": True}))
        self.assertEqual(with_tool.status, SUCCEEDED)

    def test_ramp_is_motion_command_not_task_action_but_still_gated(self):
        pr = __import__("meic_livo.protocol", fromlist=["RAMPS"]).RAMPS
        self.assertIn(Flag.RAMP_UP, pr)
        mcu = VirtualMCU(lift_up=False)
        mcu.feed(Drive().wire(1))
        st = decode_status(mcu.feed(Drive(0.2, 0.0, Flag.RAMP_UP).wire(2))[0])
        self.assertEqual(st["task"], 0)
        self.assertEqual(st["status"], IDLE)
        self.assertEqual(mcu.last_cmd[0], 0.2)
        # READY 撤销后不再输出（例如超时）
        mcu.tick(2.0 + 0.11)
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))
        self.assertTrue(mcu.lost)
        # 未 STOP 对时前，恢复的 RAMP 帧无效
        mcu.feed(Drive(0.2, 0.0, Flag.RAMP_UP).wire(3))
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))

    def test_timeout_holds_then_requires_stop_resync(self):
        mcu = VirtualMCU(lift_up=True)
        mcu.feed(Drive().wire(1))
        mcu.feed(Drive(flag=Flag.STAIRS).wire(2, 42))
        mcu.feed(Drive(0.1, 0.0, Flag.STAIRS).wire(3, 42, True))
        self.assertEqual(mcu.last_cmd[0], 0.1)
        # 仿真时间独立推进 110 ms 无新帧 → 驻停
        frames = mcu.tick(1.0 + 0.11)
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))
        self.assertTrue(mcu.lost)
        self.assertEqual(mcu.status, FAILED)
        self.assertEqual(len(frames), 1)
        st = decode_status(frames[0])
        self.assertEqual(st["status"], FAILED)
        self.assertNotEqual(st["fault"], 0)
        # 没 STOP 前的旧任务 EXECUTE 不会恢复
        mcu.feed(Drive(0.1, 0.0, Flag.STAIRS).wire(4, 42, True))
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))
        # STOP 重新同步 → READY，IDLE
        st = decode_status(mcu.feed(Drive().wire(5))[0])
        self.assertEqual(st["status"], IDLE)
        self.assertTrue(st["bits"] & READY)
        self.assertFalse(mcu.lost)
        # 旧任务号不能复活
        self.assertEqual(decode_status(mcu.feed(Drive(flag=Flag.STAIRS).wire(6, 42))[0])["status"], FAILED)

    def test_drive_timeout_stops_without_task(self):
        mcu = VirtualMCU()
        mcu.feed(Drive().wire(1))
        mcu.feed(Drive(0.3, 0.1, Flag.DRIVE).wire(2))
        self.assertEqual(mcu.last_cmd[:2], (0.3, 0.1))
        mcu.tick(0.5 + 0.11)
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))
        self.assertTrue(mcu.lost)
        # 没有新 STOP 不恢复
        mcu.feed(Drive(0.3, 0.1, Flag.DRIVE).wire(3))
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))
        mcu.feed(Drive().wire(4))
        self.assertFalse(mcu.lost)
        mcu.feed(Drive(0.3, 0.1, Flag.DRIVE).wire(5))
        self.assertEqual(mcu.last_cmd[:2], (0.3, 0.1))

    def test_corrupt_crc_does_not_feed_watchdog(self):
        mcu = VirtualMCU()
        mcu.feed(Drive().wire(1), now=0.0)
        bad = bytearray(Drive(0.1, 0, Flag.DRIVE).wire(2))
        bad[-1] ^= 0xFF
        self.assertEqual(mcu.feed(bytes(bad), now=0.05), [])
        mcu.tick(0.12 + 0.01)
        self.assertTrue(mcu.lost, "坏 CRC 不能feed看门狗")

    def test_duplicate_and_out_of_order_are_ignored(self):
        dec = CommandDecoder()
        a = Drive(0.1, 0, Flag.DRIVE).wire(10)
        b = Drive(0.2, 0, Flag.DRIVE).wire(11)
        c = Drive(0.3, 0, Flag.DRIVE).wire(9)  # 旧序号
        self.assertEqual(len(dec.feed(a)), 1)
        self.assertEqual(len(dec.feed(a)), 0, "重复帧必须被拒绝")
        self.assertEqual(len(dec.feed(b)), 1)
        self.assertEqual(len(dec.feed(c)), 0, "乱序旧帧必须被拒绝")

    def test_stop_revokes_running_output_and_echo_idle(self):
        mcu = VirtualMCU(lift_up=True)
        mcu.feed(Drive().wire(1))
        mcu.feed(Drive(flag=Flag.STAIRS).wire(2, 42))
        mcu.feed(Drive(0.1, 0, Flag.STAIRS).wire(3, 42, True))
        self.assertEqual(mcu.last_cmd[0], 0.1)
        st = decode_status(mcu.feed(Drive().wire(4))[0])
        self.assertEqual((st["status"], st["task"], st["echo"]), (IDLE, 0, 0))
        self.assertEqual(mcu.last_cmd, (0.0, 0.0, 0.0))

    def test_place_needs_released_evidence(self):
        mcu = VirtualMCU(tool=True)
        mcu.feed(Drive().wire(1))
        mcu.feed(Drive(flag=Flag.PLACE).wire(2, 8))
        mcu.feed(Drive(flag=Flag.PLACE).wire(3, 8, True))
        self.assertFalse(mcu.confirm(1, 8, Flag.PLACE, {"released": False}))
        self.assertTrue(mcu.confirm(1, 8, Flag.PLACE, {"released": True}))


if __name__ == "__main__":
    unittest.main()
