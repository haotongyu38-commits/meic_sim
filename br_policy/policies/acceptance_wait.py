# -*- coding: utf-8 -*-
"""P05 验收用：只返回 wait 的 Python 策略（证明网页/CLI 真的由 Python 接管）。"""
from policy import BasePolicy, _act


class AcceptanceWaitPolicy(BasePolicy):
    name = "acceptance_wait"

    def decide(self, observation):
        return _act("wait", confidence=0.2, reason="验收：始终等待")
