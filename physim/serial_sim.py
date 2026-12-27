# -*- coding: utf-8 -*-
"""带时间戳的仿真串口传输（P02）。

物理步长 0.0025 s，控制周期 0.02 s（50 Hz）。这里把字节放进按仿真时刻排序的
队列，而不是在主循环里同步调用；可选故障函数可以丢帧、改 CRC、重复或延迟。
所有时间均为仿真秒，不使用墙钟。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable, Optional, Sequence

FaultFn = Callable[[int, float, bytes], Optional[object]]


@dataclass
class TransportStats:
    down_sent: int = 0
    down_dropped: int = 0
    up_sent: int = 0
    up_dropped: int = 0
    down_delivered: int = 0
    up_delivered: int = 0
    corrupt_injected: int = 0
    duplicates_injected: int = 0
    late_injected: int = 0


@dataclass
class SimulatedTransport:
    down_latency: float = 0.006
    up_latency: float = 0.006
    down_fault: Optional[FaultFn] = None
    up_fault: Optional[FaultFn] = None
    stats: TransportStats = field(default_factory=TransportStats)

    def __post_init__(self):
        self.down = []  # (due_time, seq, bytes)
        self.up = []
        self._down_n = 0
        self._up_n = 0

    def _apply(self, fn, index, now, data):
        if fn is None:
            return [(data, 0.0)]
        out = fn(index, now, data)
        if out is None:
            return []
        if isinstance(out, (bytes, bytearray)):
            return [(bytes(out), 0.0)]
        if isinstance(out, tuple) and len(out) == 2 and isinstance(out[0], (bytes, bytearray)):
            return [(bytes(out[0]), float(out[1]))]
        items = []
        for item in out:
            if isinstance(item, (bytes, bytearray)):
                items.append((bytes(item), 0.0))
            elif isinstance(item, tuple):
                items.append((bytes(item[0]), float(item[1])))
        return items

    def host_send(self, data: bytes, now: float) -> None:
        self.stats.down_sent += 1
        produced = self._apply(self.down_fault, self._down_n, now, data)
        self._down_n += 1
        if not produced:
            self.stats.down_dropped += 1
            return
        if len(produced) > 1:
            self.stats.duplicates_injected += len(produced) - 1
        for payload, extra in produced:
            if extra > 0:
                self.stats.late_injected += 1
            self.down.append((now + self.down_latency + extra, self._down_n, payload))
        self.down.sort(key=lambda x: (x[0], x[1]))

    def mcu_send(self, frames: Sequence[bytes], now: float) -> None:
        for frame in frames:
            self.stats.up_sent += 1
            produced = self._apply(self.up_fault, self._up_n, now, frame)
            self._up_n += 1
            if not produced:
                self.stats.up_dropped += 1
                continue
            if len(produced) > 1:
                self.stats.duplicates_injected += len(produced) - 1
            for payload, extra in produced:
                if extra > 0:
                    self.stats.late_injected += 1
                self.up.append((now + self.up_latency + extra, self._up_n, payload))
        self.up.sort(key=lambda x: (x[0], x[1]))

    def deliver_down(self, now: float) -> list[bytes]:
        out = []
        while self.down and self.down[0][0] <= now + 1e-12:
            out.append(self.down.pop(0)[2])
            self.stats.down_delivered += 1
        return out

    def deliver_up(self, now: float) -> list[bytes]:
        out = []
        while self.up and self.up[0][0] <= now + 1e-12:
            out.append(self.up.pop(0)[2])
            self.stats.up_delivered += 1
        return out

    def pending(self) -> dict:
        return {"down": len(self.down), "up": len(self.up)}
