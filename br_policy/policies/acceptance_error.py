# -*- coding: utf-8 -*-
"""P05 验收用：decide 抛异常，宿主必须记录失败并保留分母。"""
from policy import BasePolicy


class AcceptanceErrorPolicy(BasePolicy):
    name = "acceptance_error"

    def decide(self, observation):
        raise RuntimeError("intentional acceptance error")
