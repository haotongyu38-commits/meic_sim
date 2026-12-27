# -*- coding: utf-8 -*-
"""虚拟 MCU（下位机侧）：复用 meic_livo 的 MEIC v2 协议。

meic_livo 是用户自己的 BR 上位机框架（github.com/haotongyu38-commits/meic_livo），
其中 `protocol.py` + `firmware/meic_v2.h` 是权威的 MEIC v2 串口协议：
  - 下行 CONTROL 22 字节，上行 STATUS 27 字节，CRC16/CCITT-FALSE。
  - 动作码 Flag(STOP/DRIVE/STAIRS/LEDGE/RAMP_UP/DOWN/TURN_L/R/ACQUIRE/PLACE/...)。

本模块不做协议，直接 import meic_livo.protocol，只实现下位机侧：拆包、驱动仿真、
回 STATUS。与 nvwa_133 的 MEIC v1（无 CRC）不是一回事，不要混用。
"""
from __future__ import annotations

import os
import sys
from pathlib import Path
from typing import List, Optional, Tuple

# 复用 meic_livo（与 meic_sim 同级）
MEIC_LIVO = Path("/data/workspace/meic_livo")
if str(MEIC_LIVO / "ros/meic_livo") not in sys.path:
    sys.path.insert(0, str(MEIC_LIVO / "ros/meic_livo"))

from meic_livo.protocol import (  # noqa: E402
    BRAKE, ENABLE, EXECUTE, REQUEST, READY, BRAKE_OK,
    IDLE, RUNNING, SUCCEEDED, FAILED, STATUS,
    CommandDecoder, Flag, encode,
)

CLIMBS = {Flag.STAIRS, Flag.LEDGE, Flag.STAIRS_DOWN, Flag.LEDGE_DOWN}
RAMPS = {Flag.RAMP_UP, Flag.RAMP_DOWN}
ACTIONS = CLIMBS | {Flag.ACQUIRE, Flag.PLACE}
TURNS = {Flag.TURN_LEFT, Flag.TURN_RIGHT}


class VirtualMCU:
    """下位机侧：接收 CONTROL，驱动仿真底盘/机构，回 STATUS（与 meic_v2.h 语义一致）。"""

    def __init__(self, sim_cmd_sink=None):
        self.decoder = CommandDecoder()
        self.sim_cmd_sink = sim_cmd_sink  # callable(flag, (vx_m_s, vy_m_s, wz_rad_s)) 或 None
        self.seq = 0
        self.bits = READY | BRAKE_OK  # 能力位：READY + 制动可用（无升降/持矿能力缺省关闭）
        self.status = IDLE
        self.task = 0
        self.flag = Flag.STOP
        self.remaining_s = 180
        self.ack = 0
        self.last_cmd = (0.0, 0.0, 0.0)

    # ---- 上位机（模拟 Link.issue）侧 ------------------------------------
    def wire(self, drive, task=0, running=False):
        """生成一条 CONTROL 帧（供测试/仿真模拟上位机下发），序号递增。"""
        data = drive.wire(self.seq, task, running)
        self.seq = (self.seq + 1) & 0xFFFF
        return data

    # ---- 下位机侧 ------------------------------------------------------
    def feed(self, data: bytes) -> List[bytes]:
        """喂入字节流，返回要回传给上位机的 STATUS 帧列表。"""
        out = []
        for cmd in self.decoder.feed(data):
            self.ack = cmd.seq
            self._apply(cmd)
            out.append(self._status())
        return out

    def _apply(self, cmd):
        drive = cmd.drive
        flag = drive.flag
        # 运动映射：平地/坡道用 XY；原地转向用 ±0.085 rad/s（SERIAL.md 约定）。
        if flag == Flag.DRIVE:
            wz = 0.0
            self.last_cmd = (drive.vx, drive.vy, wz)
        elif flag in TURNS:
            wz = 0.085 if flag == Flag.TURN_LEFT else -0.085
            self.last_cmd = (0.0, 0.0, wz)
        elif flag == Flag.STOP:
            self.last_cmd = (0.0, 0.0, 0.0)
        elif flag in RAMPS or flag in CLIMBS:
            self.last_cmd = (drive.vx, drive.vy, 0.0)
        else:  # ACQUIRE / PLACE
            self.last_cmd = (0.0, 0.0, 0.0)

        if self.sim_cmd_sink is not None:
            self.sim_cmd_sink(flag, self.last_cmd)

        # 机构动作状态机（REQUEST -> RUNNING -> SUCCEEDED，STOP 复位）
        if flag in ACTIONS and cmd.task:
            self.task, self.flag = cmd.task, flag
            self.status = RUNNING
            if flag in CLIMBS or flag in RAMPS:
                if cmd.bits & EXECUTE:
                    self.status = SUCCEEDED
        elif flag == Flag.STOP:
            self.task, self.flag = 0, Flag.STOP
            self.status = IDLE

    def _status(self) -> bytes:
        bits = self.bits
        if self.status == RUNNING:
            bits = self.bits  # 保持能力位
        echo = int(self.flag) if self.task else 0
        remaining = int(self.remaining_s)
        return encode(STATUS, self.seq, bits, self.status, self.task,
                      remaining, echo, self.ack, 0)

    def set_remaining(self, seconds: float):
        self.remaining_s = seconds


__all__ = ["VirtualMCU", "Flag", "encode", "STATUS", "CommandDecoder",
           "BRAKE", "ENABLE", "EXECUTE", "REQUEST", "READY", "BRAKE_OK",
           "IDLE", "RUNNING", "SUCCEEDED", "FAILED"]
