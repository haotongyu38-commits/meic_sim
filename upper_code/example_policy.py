# -*- coding: utf-8 -*-
"""Drop-in upper-computer policy example for the MuJoCo D455 camera loop.

Put your own file in upper_code/ implementing one of:
    class Policy:  reset(context); decide(observation) -> action dict
    def create_policy(): return object with reset/decide
    def decide(observation) -> action dict
Run:
    .venv/bin/python scripts/test_camera_policy.py --file upper_code/example_policy.py
"""
class Policy:
    name = "camera_example"

    def reset(self, context):
        self.side = context.get("side", "red")

    def decide(self, obs):
        side = self.side
        fs = []
        for t in obs.get("towers", []):
            l = t.get("observed_layers")
            if t.get("visible") and isinstance(l, list) and len(l) == 3 and l[2] != side:
                fs.append(t)
        if fs:
            best = max(fs, key=lambda t: (t.get("level", 1) * 40 - t.get("distance_m", 0)))
            return {"intent": "flip", "towerId": best["id"], "confidence": 0.7,
                    "reason": "示例上位机策略：翻最近的对方满塔顶"}
        return {"intent": "wait", "confidence": 0.4, "reason": "示例上位机策略：无目标"}
