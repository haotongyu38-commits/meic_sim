# -*- coding: utf-8 -*-
"""示例自定义策略：激进取塔（重新导入，无需改 policy.py）。

放到 br_policy/policies/ 下即可被自动发现并注册进 POLICIES，
可在 benchmark / GUI 里与 baseline、greedy 等做同题对比。

策略逻辑：有球必先放球；否则优先完成 L2 塔（收益最高），不看距离与剩余时间。
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from policy import BasePolicy, _act, _visible_towers  # noqa: E402


class AggressivePolicy(BasePolicy):
    name = "aggressive_example"

    def decide(self, observation):
        obs = observation
        cargo = [c["object_type"] for c in obs.get("cargo", [])]
        if "ball" in cargo:
            return _act("placeBall", confidence=0.95, reason="激进：先放球")
        visible = _visible_towers(obs)
        # 优先 L2：需要 block(层<2) 或 cap(层==2)
        l2 = [t for t in visible if t["level"] == 2]
        if cargo and cargo[0] == "block":
            cands = [t for t in l2 if len(t["observed_layers"]) < 2]
            cands = cands or [t for t in visible if len(t["observed_layers"]) < 2]
            if cands:
                best = max(cands, key=lambda t: (t["level"], -t["distance_m"]))
                return _act("build", towerId=best["id"], confidence=0.7, reason="激进：优先 L2 大块")
        if cargo and cargo[0] == "cap":
            cands = [t for t in l2 if len(t["observed_layers"]) == 2]
            cands = cands or [t for t in visible if len(t["observed_layers"]) == 2]
            if cands:
                best = max(cands, key=lambda t: (t["level"], -t["distance_m"]))
                return _act("build", towerId=best["id"], confidence=0.7, reason="激进：优先 L2 塔顶")
        pad = obs.get("transfer_pad", {})
        if not cargo and pad.get("blocks", 0) + pad.get("caps", 0) > 0:
            return _act("load", confidence=0.7, reason="激进：去加载")
        return _act("wait", confidence=0.4, reason="激进：待命")
