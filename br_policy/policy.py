# -*- coding: utf-8 -*-
from pathlib import Path
"""BR 自主决策算法接口（Python 版）。

这是你自己的 BR 上位机算法的落点。只需要实现 reset(context) 和
decide(observation)，返回高层动作 dict，不需要输出轮速或位姿。

观测结构与前端 src/perception.js 完全一致（schema v2，合成观测，非真实传感器）：
    observation = {
      "schema": "meic_sim.observation.v2",
      "side": "red", "remaining_s": 25.0, "received_at_s": 155.0,
      "ego": {"pose": {"x","z","yaw","level"}, "confidence","vx","vz","omega",
              "docked","upper","penalty_s"},
      "cargo": [{"object_type":"block|cap|ball","slot_id":0,"held":True}],
      "mechanism": {"task":{"kind"}|None,"progress","gripper_open","faults":[]},
      "towers": [{"id":0,"level":1,"bearing_rad","distance_m",
                  "observed_layers":["red"]|None,"visible":True,"state":"visible|remembered|unknown",
                  "occluded":False,"evidence_age_s":0.0|None}],
      "transfer_pad": {"bearing_rad","distance_m","blocks":int|None,"caps":int|None,
                       "visible":bool,"state":"visible|remembered|unknown","evidence_age_s":0.0|None},
      "ball": {"status":"unknown|available|held|placed","state":"unknown|visible|remembered|held",
               "body_position":{x,z}|None,"bearing_rad":float|None,"distance_m":float|None,
               "visible":bool,"evidence_age_s":float|None},
      "opponent": {"bearing_rad","distance_m","visible","state","evidence_age_s"} | None,
      "static": {"tower_layout":[{"id","x","z","level"}]},
      "history":[...]
    }

unknown 表示没观测到：blocks/caps/bearing/distance 等一律是 None，不是 0。
episode_id/场景种子/文件名/裁判事件不在观测里。

动作契约（高层意图，低层负责路线/对准/能力校验/故障停车）：
    {"intent": "wait"|"load"|"build"|"placeBall"|"flip"|"stop",
     "towerId": int|None, "confidence": 0.0~1.0, "reason": "可解释理由"}

禁止事项：禁止读取比赛引擎对象、场景种子、场景文件名、隐藏物料、真值坐标、
对手计划、裁判答案、未来观测。观测里能拿到的字段才是合法输入。
"""


class BasePolicy:
    name = "base"

    def reset(self, context):
        """context: {"side": "red", "remaining_s": 25.0, "rules_profile": "match", "seed": 0}"""
        self.side = context.get("side", "red")

    def decide(self, observation):
        raise NotImplementedError


def _act(intent, towerId=None, confidence=0.5, reason=""):
    return {"intent": intent, "towerId": towerId, "confidence": confidence, "reason": reason}


def _pad_known(pad):
    return (isinstance(pad, dict) and isinstance(pad.get("blocks"), (int, float))
            and isinstance(pad.get("caps"), (int, float))
            and not isinstance(pad.get("blocks"), bool) and not isinstance(pad.get("caps"), bool))


def _pad_has_material(pad):
    return _pad_known(pad) and pad["blocks"] + pad["caps"] > 0


def _visible_towers(obs):
    return [t for t in obs.get("towers", []) if t.get("visible") and t.get("observed_layers") is not None]


def _pick_tower(candidates, side, kind, remaining):
    def score(t):
        layers = t["observed_layers"]
        if kind == "block":
            s = (20 if len(layers) == 1 else 10) * t["level"]
        elif kind == "cap":
            s = 40 * t["level"]
        else:
            s = 40 * t["level"]
        s -= t.get("distance_m", 0.0) * (12 if remaining <= 12 else 3)
        if t["level"] == 2:
            s += 8
        return s
    return max(candidates, key=score)


class BaselinePolicy(BasePolicy):
    """时间感知的可解释启发式基线（与 JS baseline 一致）。"""

    name = "baseline"

    def decide(self, observation):
        obs = observation
        cargo = [c["object_type"] for c in obs.get("cargo", [])]
        remaining = obs.get("remaining_s", 180.0)
        if "ball" in cargo:
            return _act("placeBall", confidence=0.95, reason="持有五色石，前往中央基座安放")

        visible = _visible_towers(obs)
        need_block = [t for t in visible if len(t["observed_layers"]) < 2]
        need_cap = [t for t in visible if len(t["observed_layers"]) == 2]
        flippable = [t for t in visible if len(t["observed_layers"]) == 3
                     and t["observed_layers"][2] != self.side]

        pad = obs.get("transfer_pad", {})
        if len(cargo) == 0:
            if _pad_has_material(pad) and obs["ego"].get("docked"):
                return _act("load", confidence=0.9, reason="停靠交接区，加载物料")
            if _pad_has_material(pad):
                return _act("load", confidence=0.7, reason="记忆中交接区有物料，返回复核")
            if flippable and remaining > 12:
                t = _pick_tower(flippable, self.side, "flip", remaining)
                return _act("flip", towerId=t["id"], confidence=0.6, reason="翻对方塔顶以争分")
            return _act("wait", confidence=0.5, reason="无可用物料，等待交接")

        kind = cargo[0]
        if kind == "block":
            if need_block:
                t = _pick_tower(need_block, self.side, "block", remaining)
                return _act("build", towerId=t["id"], confidence=0.8, reason="向可见且可建的塔放置大块")
            if not need_cap and flippable and remaining > 12:
                t = _pick_tower(flippable, self.side, "flip", remaining)
                return _act("flip", towerId=t["id"], confidence=0.5, reason="无塔可建，改翻塔")
            return _act("wait", confidence=0.4, reason="手持大块但无可建目标，等待")
        if kind == "cap":
            if need_cap:
                t = _pick_tower(need_cap, self.side, "cap", remaining)
                return _act("build", towerId=t["id"], confidence=0.8, reason="向只差塔顶的塔放置塔顶")
            if remaining <= 15:
                return _act("stop", confidence=0.7, reason="剩余时间不足且无塔顶目标，安全停车")
            return _act("wait", confidence=0.4, reason="手持塔顶但无目标，等待")
        return _act("wait", confidence=0.5, reason="待命")


class GreedyPolicy(BasePolicy):
    """贪心：只看即时得分，忽略距离。"""

    name = "greedy"

    def decide(self, observation):
        obs = observation
        cargo = [c["object_type"] for c in obs.get("cargo", [])]
        if "ball" in cargo:
            return _act("placeBall", confidence=0.95, reason="贪心：安放五色石")
        visible = _visible_towers(obs)
        kind = cargo[0] if cargo else None
        if kind == "block":
            cands = [t for t in visible if len(t["observed_layers"]) < 2]
            if cands:
                best = max(cands, key=lambda t: (20 if len(t["observed_layers"]) == 1 else 10) * t["level"])
                return _act("build", towerId=best["id"], confidence=0.7, reason="贪心：选择即时得分最高的塔")
            flips = [t for t in visible if len(t["observed_layers"]) == 3 and t["observed_layers"][2] != self.side]
            if flips:
                best = max(flips, key=lambda t: t["level"])
                return _act("flip", towerId=best["id"], confidence=0.6, reason="贪心：翻塔争分")
        if kind == "cap":
            cands = [t for t in visible if len(t["observed_layers"]) == 2]
            if cands:
                best = max(cands, key=lambda t: t["level"] * 40)
                return _act("build", towerId=best["id"], confidence=0.7, reason="贪心：完成即时得分最高的塔")
        pad = obs.get("transfer_pad", {})
        if not cargo and _pad_has_material(pad):
            return _act("load", confidence=0.7, reason="贪心：去加载物料")
        return _act("wait", confidence=0.4, reason="贪心：待命")


class RandomPolicy(BasePolicy):
    """随机策略（下界对照，不是模型）。"""

    name = "random"

    def reset(self, context):
        super().reset(context)
        self.seed = context.get("policy_seed", context.get("seed", 1))

    def decide(self, observation):
        self.seed = (self.seed * 1103515245 + 12345) & 0xFFFFFFFF
        obs = observation
        cargo = [c["object_type"] for c in obs.get("cargo", [])]
        visible = _visible_towers(obs)
        choices = []
        if "ball" in cargo:
            return _act("placeBall", reason="随机：安放球")
        pad = obs.get("transfer_pad", {})
        if not cargo and _pad_has_material(pad):
            choices.append(_act("load"))
        kind = cargo[0] if cargo else None
        if kind == "block":
            choices += [_act("build", towerId=t["id"]) for t in visible if len(t["observed_layers"]) < 2]
        if kind == "cap":
            choices += [_act("build", towerId=t["id"]) for t in visible if len(t["observed_layers"]) == 2]
        choices += [_act("flip", towerId=t["id"]) for t in visible if len(t["observed_layers"]) == 3 and t["observed_layers"][2] != self.side]
        choices.append(_act("wait"))
        return choices[self.seed % len(choices)]


class MlpPlaceholderPolicy(BasePolicy):
    """占位“MLP”：仅把 baseline 的置信度打散，不是训练模型。"""

    name = "mlp_placeholder"

    def reset(self, context):
        super().reset(context)
        self.seed = context.get("policy_seed", context.get("seed", 3))
        self.base = BaselinePolicy()
        self.base.reset(context)

    def decide(self, observation):
        a = self.base.decide(observation)
        self.seed = (self.seed * 1664525 + 1013904223) & 0xFFFFFFFF
        a["confidence"] = max(0.0, min(1.0, a["confidence"] + ((self.seed % 100) - 50) / 1000.0))
        a["reason"] = "[占位 MLP] " + a["reason"]
        return a


POLICIES = {
    "baseline": BaselinePolicy,
    "greedy": GreedyPolicy,
    "random": RandomPolicy,
    "mlp_placeholder": MlpPlaceholderPolicy,
}


def create_policy(name, seed=None):
    if name not in POLICIES:
        raise ValueError("未知算法: %s，可用: %s" % (name, ", ".join(sorted(POLICIES))))
    return POLICIES[name]()


def discover_policies():
    """自动发现 policies/ 目录下的自定义决策策略（重新导入，无需改本文件）。

    约定：在 br_policy/policies/ 下放一个 .py 文件，里面定义一个 BasePolicy 子类，
    且该类有唯一的 name 属性。发现后自动注册进 POLICIES，供 benchmark/GUI 使用。
    """
    import importlib.util
    import sys
    here = Path(__file__).resolve().parent
    pkg = here / "policies"
    if not pkg.is_dir():
        return []
    discovered = []
    for f in sorted(pkg.glob("*.py")):
        if f.name.startswith("_"):
            continue
        modname = "meic_custom_" + f.stem
        try:
            spec = importlib.util.spec_from_file_location(modname, f)
            mod = importlib.util.module_from_spec(spec)
            sys.modules[modname] = mod
            spec.loader.exec_module(mod)
        except Exception as exc:  # 单个策略文件出错不影响其它
            discovered.append({"file": f.name, "error": str(exc)})
            continue
        for obj in vars(mod).values():
            if (isinstance(obj, type) and issubclass(obj, BasePolicy)
                    and obj is not BasePolicy and getattr(obj, "name", "")):
                POLICIES[obj.name] = obj
                discovered.append({"name": obj.name, "file": f.name})
    return discovered


# 导入时自动发现自定义策略
_discovered = discover_policies()
