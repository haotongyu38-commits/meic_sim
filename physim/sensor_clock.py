# -*- coding: utf-8 -*-
"""P08 单一仿真时钟采样器。

- 物理步长 0.0025 s 无法整除 1/30 s；用时间累加器而非“每 N 步取整”。
- 每次真正采样有唯一 frame_id、采集时刻 capture_t、发布时刻 publish_t 与 episode_id。
- 暂停期间不产生样本；恢复不补发过期帧（跳过错过的 deadline）。
- 重置清空队列、序号与缓存；旧 episode 的样本不会进入新局。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List


@dataclass
class SensorSpec:
    name: str
    hz: float
    latency_s: float = 0.0
    next_t: float = 0.0


@dataclass
class Sample:
    sensor: str
    frame_id: int
    capture_t: float
    publish_t: float
    episode_id: str


class SensorClock:
    def __init__(self, specs: Dict[str, float], *, episode_id: str = "ep-0",
                 start_t: float = 0.0):
        self.episode_id = episode_id
        self.now = float(start_t)
        self.specs: Dict[str, SensorSpec] = {}
        for name, hz in specs.items():
            if hz <= 0:
                raise ValueError("hz must be positive")
            self.specs[name] = SensorSpec(name, float(hz), 0.0, float(start_t) + 1.0 / float(hz))
        self.frame_ids = {name: 0 for name in specs}
        self.paused = False
        self.queue: List[Sample] = []
        self.dropped = 0

    def pause(self):
        self.paused = True

    def resume(self, now: float):
        """恢复时把错过的 deadline 全部跳过，不突发补发旧帧。"""
        self.paused = False
        self.now = float(now)
        for s in self.specs.values():
            if s.next_t < self.now:
                missed = int((self.now - s.next_t) * s.hz) + 1
                s.next_t += missed / s.hz
                self.dropped += missed

    def reset(self, episode_id: str, now: float):
        self.episode_id = episode_id
        self.now = float(now)
        self.paused = False
        self.queue.clear()
        for name, s in self.specs.items():
            s.next_t = self.now + 1.0 / s.hz
            self.frame_ids[name] = 0
        self.dropped = 0

    def advance(self, now: float) -> List[Sample]:
        """推进仿真时钟到 now，返回应采样的 (sensor, capture_t) 列表（按时间排序）。"""
        if now < self.now:
            raise ValueError("simulation clock went backwards")
        if self.paused:
            self.now = float(now)
            return []
        due = []
        # 逐个 deadline 触发；一次 advance 可能跨多个周期（但不会用整数步近似）。
        for name, s in self.specs.items():
            while s.next_t <= now + 1e-12:
                self.frame_ids[name] += 1
                due.append(Sample(name, self.frame_ids[name], float(s.next_t),
                                  float(s.next_t) + s.latency_s, self.episode_id))
                s.next_t += 1.0 / s.hz
        self.now = float(now)
        due.sort(key=lambda x: (x.capture_t, x.sensor))
        self.queue.extend(due)
        return due
