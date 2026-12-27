# -*- coding: utf-8 -*-
"""P05 验收用：第二次 decide 才改变动作，用来验证进程/记忆未被逐帧重置。"""
from policy import BasePolicy, _act


class AcceptanceMemoryPolicy(BasePolicy):
    name = "acceptance_memory"

    def reset(self, context):
        super().reset(context)
        self.calls = 0

    def decide(self, observation):
        self.calls += 1
        if self.calls == 1:
            return _act("wait", confidence=0.2, reason="第一次决策：等待")
        return _act("load", confidence=0.4, reason="第二次决策：记忆跨帧保留，改为加载")
