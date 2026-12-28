# -*- coding: utf-8 -*-
"""虚拟 MCU（下位机侧）：复用 meic_livo 的 MEIC v2 协议。

meic_livo 是仓库内置的 BR 上位机框架；`protocol.py` + `firmware/meic_v2.h`
是权威的 MEIC v2 串口协议（22 字节 CONTROL、27 字节 STATUS、CRC16/CCITT-FALSE）。

P02 修复的状态机要点：
  * 上下行序号独立：每次上行 STATUS 的发送序号单独递增，ack_seq 只回显已接受的
    CONTROL 序号。
  * 只有 STOP 对时后才把 READY 置 1；STOP 是最高优先级撤销许可。
  * REQUEST（零速）→ 能力检查 → RUNNING（同号）→ EXECUTE（同号）→ 后端子进程
    确认落地/越沿/停稳（或夹持/释放）→ SUCCEEDED → STOP → IDLE。
  * 第一个 EXECUTE 不再直接成功；能力不足明确 FAILED；已结束/中止任务号拒绝重启。
  * tick(now) 独立运行：没有新帧也会按仿真时间检测超时、清零输出并保持。
  * 只有受接受的 CONTROL 才更新输出；超时/故障后必须 STOP 重新同步。

注意：本模块不读定位真值，也不直接改车体位姿；它调用 sim_cmd_sink 输出轮组/机构
指令，由物理引擎推进。状态机中的“成功”只来自 confirm() 给出的实际反馈证据。
"""
from __future__ import annotations

import math
import sys
from collections import deque
from pathlib import Path
from typing import Iterable, List, Optional, Tuple

# 允许 `import physim.mcu` 与把 physim 直接放到 sys.path 的旧脚本两种方式。
try:  # pragma: no cover - import style branch
    from .paths import ensure_meic_livo
except ImportError:  # pragma: no cover
    from paths import ensure_meic_livo

ensure_meic_livo()

from meic_livo.protocol import (  # noqa: E402
    BRAKE, ENABLE, EXECUTE, REQUEST, READY, BRAKE_OK,
    IDLE, RUNNING, SUCCEEDED, FAILED, STATUS,
    LIFT_UP_OK, LIFT_DOWN_OK, ESTOP, HOLDING,
    CommandDecoder, Flag, encode,
)

CLIMBS = {Flag.STAIRS, Flag.LEDGE, Flag.STAIRS_DOWN, Flag.LEDGE_DOWN}
RAMPS = {Flag.RAMP_UP, Flag.RAMP_DOWN}
ACTIONS = CLIMBS | {Flag.ACQUIRE, Flag.PLACE}
TURNS = {Flag.TURN_LEFT, Flag.TURN_RIGHT}

# 能力位：上下阶方向分别检查。
CAPABILITY = {
    Flag.STAIRS: LIFT_UP_OK, Flag.LEDGE: LIFT_UP_OK,
    Flag.STAIRS_DOWN: LIFT_DOWN_OK, Flag.LEDGE_DOWN: LIFT_DOWN_OK,
}

# 后端子进程必须给出的真实反馈证据（缺一不可）。
EVIDENCE_KEYS = {
    Flag.STAIRS: ('landed', 'past_edge', 'settled'),
    Flag.LEDGE: ('landed', 'past_edge', 'settled'),
    Flag.STAIRS_DOWN: ('landed', 'past_edge', 'settled'),
    Flag.LEDGE_DOWN: ('landed', 'past_edge', 'settled'),
    Flag.RAMP_UP: ('landed', 'past_edge', 'settled'),
    Flag.RAMP_DOWN: ('landed', 'past_edge', 'settled'),
    Flag.ACQUIRE: ('holding',),
    Flag.PLACE: ('released',),
}

# 虚拟下位机可调参数。timeout_s 对应 SERIAL.md 的 100 ms 建议值。
DEFAULT_TIMEOUT_S = 0.10


class VirtualMCU:
    """下位机侧：接收 CONTROL，驱动仿真底盘/机构，回 STATUS（与 meic_v2.h 语义一致）。"""

    def __init__(self, sim_cmd_sink=None, *, lift_up: bool = False, lift_down: bool = False,
                 tool: bool = False, timeout_s: float = DEFAULT_TIMEOUT_S,
                 remaining_s: float = 180.0):
        self.decoder = CommandDecoder()
        self.sim_cmd_sink = sim_cmd_sink  # callable(flag, (vx_m_s, vy_m_s, wz_rad_s)) 或 None
        self.seq = 0            # 仅用于测试助手 wire() 的上位机发送序号
        self.status_seq = 0     # 上行 STATUS 序号：独立、每次新状态递增、65535 回绕
        self.bits = BRAKE_OK | (LIFT_UP_OK if lift_up else 0) | (LIFT_DOWN_OK if lift_down else 0)
        self.tool_capable = bool(tool)
        self.ready_synced = False
        self.timeout_s = float(timeout_s)
        self.status = IDLE
        self.task = 0
        self.flag = Flag.STOP
        self.remaining_s = float(remaining_s)
        self.ack = 0
        self.fault = 0
        self.last_cmd = (0.0, 0.0, 0.0)
        self.executing = False
        self.lost = False
        self.now = 0.0
        self.last_valid_cmd_time: Optional[float] = None
        self.last_success_at: Optional[float] = None
        self.retired_tasks = []
        self._retired_set = set()
        self.events: deque = deque(maxlen=4096)

    # ---- 上位机（模拟 Link.issue）侧 ------------------------------------
    def wire(self, drive, task=0, running=False):
        """生成一条 CONTROL 帧（供测试/仿真模拟上位机下发），序号递增。"""
        data = drive.wire(self.seq, task, running)
        self.seq = (self.seq + 1) & 0xFFFF
        return data

    # ---- 辅助 ----------------------------------------------------------
    def _log(self, now, kind, **kw):
        self.events.append({"t": float(now), **kw, "kind": kind})

    def _retire(self, task):
        if task and task not in self._retired_set:
            self._retired_set.add(task)
            self.retired_tasks.append(task)
            if len(self.retired_tasks) > 256:
                old = self.retired_tasks.pop(0)
                self._retired_set.discard(old)

    def _capable(self, flag):
        if flag in CAPABILITY:
            return bool(self.bits & CAPABILITY[flag])
        if flag in (Flag.ACQUIRE, Flag.PLACE):
            return self.tool_capable
        return True

    def _emit_output(self, flag, cmd):
        self.last_cmd = (float(cmd[0]), float(cmd[1]), float(cmd[2]))
        if self.sim_cmd_sink is not None:
            self.sim_cmd_sink(flag, self.last_cmd)

    def _zero(self, flag=Flag.STOP):
        self._emit_output(flag, (0.0, 0.0, 0.0))

    def _interlock(self):
        return (not (self.bits & BRAKE_OK) or bool(self.bits & ESTOP)
                or round(self.remaining_s) == 0)

    def _inhibit(self, now, reason, code):
        self.bits &= ~READY
        self.ready_synced = False
        self.executing = False
        self.fault = code
        if self.task:
            self.status = FAILED
            self._retire(self.task)
        self._zero()
        self._log(now, "inhibit", reason=reason, task=self.task)

    def _check_interlocks(self, now):
        if self._interlock():
            if self.fault != 5 or self.bits & READY or self.executing:
                self._inhibit(now, "motion_interlock", 5)
                return True
        elif not self.bits & READY and (self.executing or any(self.last_cmd)):
            self._inhibit(now, "ready_lost", 5)
            return True
        elif self.task and self.status == RUNNING and not self._capable(self.flag):
            self._inhibit(now, "capability_lost", 2)
            return True
        return False

    # ---- 下位机状态机 --------------------------------------------------
    def _apply(self, cmd, now):
        drive = cmd.drive
        flag = Flag(drive.flag)
        self._log(now, "control", seq=cmd.seq, flag=int(flag), task=cmd.task,
                  vx=drive.vx, vy=drive.vy, bits=cmd.bits)

        if flag == Flag.STOP:
            # STOP：最高优先级；撤销任务、回 IDLE、清故障，之后才允许 READY 对时。
            if self.task:
                self._retire(self.task)
            self.task, self.flag, self.status = 0, Flag.STOP, IDLE
            self.executing = False
            self.lost = False
            self._zero(Flag.STOP)
            if self._interlock():
                self._inhibit(now, "motion_interlock", 5)
                return False
            self.fault = 0
            if self.ready_synced:
                self.bits |= READY
            self.ready_synced = True
            return True

        self._check_interlocks(now)
        if self.lost or not self.bits & READY:
            self._zero()
            return False

        if flag in RAMPS or flag == Flag.DRIVE or flag in TURNS:
            if self.task:
                if self.status == RUNNING:
                    self._inhibit(now, "action_change_without_stop", 6)
                return False
            wz = {Flag.TURN_LEFT: 0.085, Flag.TURN_RIGHT: -0.085}.get(flag, 0.0)
            self._emit_output(flag, (drive.vx, drive.vy, wz))
            self.status = IDLE
            return True

        if flag in ACTIONS:
            task = cmd.task
            if not task:
                return False
            if self.task == 0:
                # 新的 REQUEST：记录任务号并做能力/重放检查，回 RUNNING 或 FAILED。
                self.task, self.flag = task, flag
                self.executing = False
                if cmd.bits & EXECUTE:
                    # 没有先收到零速 REQUEST 就 EXECUTE：拒绝，不能当成请求或成功。
                    self.status, self.fault = FAILED, 4
                    self._log(now, "reject", reason="execute_without_request", task=task, flag=int(flag))
                elif task in self._retired_set:
                    self.status, self.fault = FAILED, 1
                    self._log(now, "reject", reason="retired_task", task=task, flag=int(flag))
                elif not self._capable(flag):
                    self.status, self.fault = FAILED, 2
                    self._log(now, "reject", reason="capability", task=task, flag=int(flag))
                else:
                    self.status = RUNNING
                    self.fault = 0
                    self._log(now, "running", task=task, flag=int(flag))
                self._zero(Flag.STOP)
                return self.status == RUNNING

            if self.task == task and self.flag == flag:
                if self.status == RUNNING:
                    if cmd.bits & EXECUTE:
                        self.executing = True
                        self._emit_output(flag, (drive.vx, drive.vy, 0.0))
                    else:
                        self.executing = False
                        self._zero(Flag.STOP)
                elif self.status == SUCCEEDED:
                    # 重复 EXECUTE 不能重新启动已成功的任务。
                    self._zero(Flag.STOP)
                return self.status in (RUNNING, SUCCEEDED)

            if self.status == RUNNING:
                self._inhibit(now, "action_change_without_stop", 6)
            return False

        self._log(now, "reject", reason="unknown_flag", flag=int(flag))
        return False

    def feed(self, data: bytes, now: Optional[float] = None) -> List[bytes]:
        """喂入字节流，返回要回传给上位机的 STATUS 帧列表。"""
        t = self.now if now is None else float(now)
        out: List[bytes] = []
        for cmd in self.decoder.feed(data):
            self.ack = cmd.seq
            # ACK 回显已解码的帧。看门狗只由实际接受的 STOP 或控制事务续期。
            if self._apply(cmd, t):
                self.last_valid_cmd_time = t
            out.append(self._status())
        return out

    def confirm(self, now: float, task: int, flag, evidence: dict) -> bool:
        """后端子进程反馈真实完成证据后才允许 SUCCEEDED。

        evidence: dict；所需键见 EVIDENCE_KEYS（例如 landed/past_edge/settled，
        holding/released）。缺少任何一项都保持 RUNNING。
        """
        try:
            flag = Flag(flag)
        except Exception:  # noqa: BLE001
            return False
        self._check_interlocks(now)
        if self.status != RUNNING or not self.executing or self.task != task or self.flag != flag:
            return False
        need = EVIDENCE_KEYS.get(flag, ())
        if not need or not all(bool(evidence.get(k)) for k in need):
            return False
        self.status = SUCCEEDED
        if flag == Flag.ACQUIRE:
            self.bits |= HOLDING
        elif flag == Flag.PLACE:
            self.bits &= ~HOLDING
        self.executing = False
        self.last_success_at = float(now)
        self._log(now, "succeeded", task=task, flag=int(flag), evidence={k: bool(evidence.get(k)) for k in need})
        self._zero(Flag.STOP)
        return True

    def tick(self, now: float) -> List[bytes]:
        """独立时间推进：无新 CONTROL 帧也检测超时并保持。返回超时 STATUS（若有）。"""
        self.now = float(now)
        changed = self._check_interlocks(now)
        if (self.last_valid_cmd_time is not None and not self.lost
                and now - self.last_valid_cmd_time > self.timeout_s + 1e-12):
            self.lost = True
            self.bits &= ~READY
            self.ready_synced = False
            self.executing = False
            self._zero(Flag.STOP)
            if self.task:
                self.status = FAILED
                self.fault = 3
                self._log(now, "timeout", task=self.task, flag=int(self.flag))
                self._retire(self.task)
            else:
                self._log(now, "timeout", task=0, flag=int(self.flag))
            changed = True
        return [self._status()] if changed else []

    def _status(self) -> bytes:
        bits = self.bits & 0x3F
        echo = int(self.flag) if self.task else 0
        task = self.task if self.task else 0
        frame = encode(STATUS, self.status_seq, bits, self.status, task,
                       int(round(self.remaining_s)), echo, self.ack, self.fault)
        self.status_seq = (self.status_seq + 1) & 0xFFFF
        return frame

    def set_remaining(self, seconds: float):
        self.remaining_s = float(seconds)

    def set_available_capabilities(self, *, lift_up=None, lift_down=None, tool=None):
        """用于显式能力注入（验收里的“无升降能力”等）。不会自动从仿真真值推断。"""
        if lift_up is not None:
            self.bits = (self.bits | LIFT_UP_OK) if lift_up else (self.bits & ~LIFT_UP_OK)
        if lift_down is not None:
            self.bits = (self.bits | LIFT_DOWN_OK) if lift_down else (self.bits & ~LIFT_DOWN_OK)
        if tool is not None:
            self.tool_capable = bool(tool)

    def assert_stopped(self):
        """测试助手：输出是否已归零且不处于可执行状态。"""
        return (not self.executing) and all(abs(x) < 1e-12 for x in self.last_cmd)


__all__ = ["VirtualMCU", "Flag", "encode", "STATUS", "CommandDecoder",
           "BRAKE", "ENABLE", "EXECUTE", "REQUEST", "READY", "BRAKE_OK",
           "IDLE", "RUNNING", "SUCCEEDED", "FAILED", "ESTOP", "HOLDING",
           "LIFT_UP_OK", "LIFT_DOWN_OK",
           "CLIMBS", "RAMPS", "ACTIONS", "TURNS", "EVIDENCE_KEYS"]
