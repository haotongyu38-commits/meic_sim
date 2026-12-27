# -*- coding: utf-8 -*-
"""P05 验收用：decide 睡 2 秒，触发宿主超时取消。"""
import time

from policy import BasePolicy, _act


class AcceptanceTimeoutPolicy(BasePolicy):
    name = "acceptance_timeout"

    def decide(self, observation):
        time.sleep(2.0)
        return _act("wait", confidence=0.1, reason="不应等到这个结果")
