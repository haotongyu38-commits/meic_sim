# -*- coding: utf-8 -*-
"""收益优先决策树（Python 上位机版，对应 Nuwa-R1/src/strategy.js 的 maxprofit）。

放到 br_policy/policies/ 即被自动发现为 `maxprofit_py`，可直接在整局逻辑仿真里
与 baseline/greedy 同题对比。只用 observation 的 visible/remembered/unknown 字段。
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from policy import BasePolicy, _act  # noqa: E402


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


class MaxProfitPolicy(BasePolicy):
    name = "maxprofit_py"

    def reset(self, context):
        self.side = context.get("side", "red")

    def decide(self, observation):
        obs = observation
        side = self.side
        cargo = [c["object_type"] for c in obs.get("cargo", [])]
        rem = float(obs.get("remaining_s") or 0.0)
        towers = obs.get("towers", []) or []
        layout = (obs.get("static") or {}).get("tower_layout", []) or []
        xof = {q["id"]: q.get("x") for q in layout}

        def layers(t):
            l = t.get("observed_layers")
            return l if isinstance(l, list) else None

        def is_full(t):
            l = layers(t)
            return bool(l and len(l) == 3 and l[2] == side)

        own_full = [t for t in towers if is_full(t)]
        shared_full = [t for t in own_full if t.get("level") == 2 or xof.get(t.get("id")) == 0]
        protected = len(own_full) >= 2 and len(shared_full) >= 1
        ball = obs.get("ball") or {}
        ball_unplaced = ball.get("status") != "placed"
        protected_bonus = 250 if ball_unplaced else 80

        if "ball" in cargo:
            return _act("placeBall", confidence=.99, reason="收益树：持五色石 → 安放 (250)")
        kind = cargo[0] if cargo else None

        def eta(t, action_s):
            return float(t.get("distance_m") or 0.0) / .9 + action_s

        def fresh_penalty(t):
            if t.get("visible"):
                return 0.0
            return 5.0 + float(t.get("evidence_age_s") or 0.0) * 1.6

        def protection_bonus_after_cap(t):
            if protected:
                return 0
            nf = len(own_full) + 1
            ns = len(shared_full) + (1 if (t.get("level") == 2 or xof.get(t.get("id")) == 0) else 0)
            if nf >= 2 and ns >= 1:
                return protected_bonus
            if t.get("level") == 2 or xof.get(t.get("id")) == 0:
                return 30
            return 0

        def build_value(t):
            l = layers(t)
            if l is None or len(l) > 2:
                return None
            if kind == "block":
                if len(l) >= 2:
                    return None
                gain = (20 if len(l) == 1 else 10) * t["level"]
                v = gain + ((12 if len(l) == 1 else 2) * t["level"])
                if t["level"] == 2 or xof.get(t.get("id")) == 0:
                    v += 6
                return v
            if kind == "cap":
                if len(l) != 2:
                    return None
                v = 40 * t["level"] + protection_bonus_after_cap(t)
                if l[0] == side:
                    v += 4
                if l[1] == side:
                    v += 6
                return v
            return None

        def flip_value(t):
            l = layers(t)
            if l is None or len(l) != 3 or l[2] == side:
                return None
            v = 40 * t["level"]
            if l[0] == side and l[1] == side:
                nf = len(own_full) + 1
                if (not protected and nf >= 2
                        and (t["level"] == 2 or xof.get(t.get("id")) == 0 or shared_full)):
                    v += protected_bonus
                else:
                    v += 10
            return v - 4

        def choose(cands):
            best, bv = None, None
            for t in cands:
                v = build_value(t)
                if v is None:
                    continue
                v = v - fresh_penalty(t) - float(t.get("distance_m") or 0.0) * (3.5 if rem <= 18 else 1.6)
                if bv is None or v > bv:
                    best, bv = t, v
            return (best, bv) if best is not None else None

        def choose_flip(cands):
            best, bv = None, None
            for t in cands:
                v = flip_value(t)
                if v is None:
                    continue
                v = v - fresh_penalty(t) - float(t.get("distance_m") or 0.0) * (3.0 if rem <= 18 else 1.2)
                if bv is None or v > bv:
                    best, bv = t, v
            return (best, bv) if best is not None else None

        known = [t for t in towers if layers(t) is not None]
        flips = choose_flip(known)

        if kind in ("block", "cap"):
            cands = [t for t in known if (len(layers(t)) < 2 if kind == "block" else len(layers(t)) == 2)]
            pick = choose(cands)
            if pick is not None and eta(pick[0], .88) <= max(0.0, rem - .5):
                t = pick[0]
                l = layers(t)
                label = "补塔顶" if kind == "cap" else ("放中段" if len(l) == 1 else "放塔基")
                return _act("build", towerId=t["id"],
                            confidence=_clamp(.65 + min(.25, pick[1] / 200), 0, .99),
                            reason=f"收益树：{label}，估值 {pick[1]:.1f}，d={t.get('distance_m')}m")
            if flips is not None and eta(flips[0], 1.55) <= max(0.0, rem - .5):
                return _act("flip", towerId=flips[0]["id"], confidence=.66,
                            reason=f"收益树：无合适建造目标 → 翻塔估值 {flips[1]:.1f}")
            return _act("wait", confidence=.45, reason="收益树：持料无已知合法目标 → 回交接区等待新观测")

        pad = obs.get("transfer_pad") or {}
        pad_known = (pad.get("state") != "unknown" and pad.get("blocks") is not None
                     and pad.get("caps") is not None and pad.get("blocks", 0) + pad.get("caps", 0) > 0)
        if pad_known:
            pv = pad.get("blocks", 0) * 8 + pad.get("caps", 0) * 16 - float(pad.get("distance_m") or 0) * 1.2
            if pv > 0:
                return _act("load", confidence=.8,
                            reason=f"收益树：交接区有料 b={pad.get('blocks')} c={pad.get('caps')} → 先装载")
        if flips is not None:
            return _act("flip", towerId=flips[0]["id"], confidence=.62,
                        reason=f"收益树：空载无料 → 翻塔估值 {flips[1]:.1f}")
        if rem <= 2:
            return _act("stop", confidence=.8, reason="收益树：时间不足，安全停车")
        return _act("wait", confidence=.5, reason="收益树：无已知可争取收益 → 等待")
