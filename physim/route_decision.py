# -*- coding: utf-8 -*-
"""meic_livo.routes.Journey 的入口选路/失败回退决策树（完整场地路线）。

这里验证的是 **meic_livo 自己的路线级决策器**：
- capability：缺 LIFT_UP_OK 时 stairs 选项被跳过，自动选 ramp；
- policy：ramp_first / stairs_first；
- fallback：WAIT 阶段 cloud_timeout/blocked → 换同层下一个入口（ramp→stairs）；
- 选定后由现有 MuJoCo 规划器闭环执行：ramp=run_integrated, stairs=run_stairs。

注意：这里不伪装成已经做了平层 Nav2；GOAL/NAV 的平层到达由已摆好的 staging 位姿模拟
（与 meic_livo/sim/mission_sim.py 相同的 staging 语义），分段执行仍走真实 MuJoCo 规划器。
"""
from __future__ import annotations

import copy
from pathlib import Path
from typing import Optional

try:
    from .paths import ROOT, ensure_meic_livo, resolve_meic_livo
except ImportError:  # pragma: no cover
    from paths import ROOT, ensure_meic_livo, resolve_meic_livo

ensure_meic_livo()
import yaml  # noqa: E402
from meic_livo.protocol import (BRAKE_OK, LIFT_UP_OK, LIFT_DOWN_OK, READY, IDLE,  # noqa: E402
                                Drive, Flag)
import numpy as np  # noqa: E402
from meic_livo.ramp import Pose, Ramp  # noqa: E402
from meic_livo.routes import Journey, load_plan  # noqa: E402
from meic_livo.stairs import Feedback  # noqa: E402

_livo_root, _ = resolve_meic_livo()
ROUTE_CONFIG = _livo_root / "ros/meic_livo/config/routes.nuwa_v4_field_red.yaml"
BITS_ALL = READY | BRAKE_OK | LIFT_UP_OK | LIFT_DOWN_OK


def _plan(policy: str, itinerary=("entry_up",)):
    cfg = yaml.safe_load(ROUTE_CONFIG.read_text())
    cfg["policy"] = policy
    cfg["itinerary"] = list(itinerary)
    for k in ("ramp_file", "stairs_file"):
        cfg[k] = str((ROUTE_CONFIG.parent / cfg[k]).resolve())
    tmp = ROOT / "artifacts" / "_tmp_routes_decision.yaml"
    tmp.parent.mkdir(parents=True, exist_ok=True)
    tmp.write_text(yaml.safe_dump(cfg))
    try:
        return load_plan(tmp)
    finally:
        tmp.unlink(missing_ok=True)


def _flat_pose(journey, now, route):
    p = Pose(now, -float(route.staging), 0.0, float(route.origin[2]) + float(route.base_z), 0.0, 0.0, 0.0)
    return p


def _samples(controller):
    """Nominal support samples (same staging convention as meic_livo/sim/mission_sim.py).
    Only used to let the selection state machine leave WAIT in this non-physics staging
    check; the subsequent segment execution is in the real MuJoCo loop."""
    r, t = controller.r, controller.terrain
    if isinstance(controller, Ramp):
        s, y = np.meshgrid(t.centres, (np.arange(8) - 3.5) * r.limit / 4)
    else:
        s, y = np.meshgrid(t.rows + .15, np.linspace(-.32, .32, 5))
    s, y = s.ravel(), y.ravel()
    z = r.surface(s)
    xy = np.column_stack([s, y]) @ r.axes + r.origin[:2]
    return np.column_stack([xy, z])


def _enter_segment(journey, t, bits, max_steps=40):
    for _ in range(max_steps):
        c = journey.controller
        c.terrain.observe(t, _samples(c))
        p = _flat_pose(journey, t, c.r)
        journey.tick(t, p, Feedback(t, IDLE, 0), bits)
        if journey.phase == "SEGMENT":
            return t
        t += .05
    raise RuntimeError(f"did not enter SEGMENT: {journey.phase}/{journey.controller.phase} {journey.reason}")


def choose_entry(policy="ramp_first", capability=True, fault_after_selection: Optional[str] = None):
    """Run Journey's ARM→GOAL→NAV→CHECK(→RETRY→...) state machine without a Nav2 stack.

    Returns dict: selected option, token, history, fallback occurred, phase.
    The flat NAV is emulated by immediately accepting/arriving at the pre-staged pose.
    """
    plan = _plan(policy)
    journey = Journey(plan)
    bits = BITS_ALL if capability else (READY | BRAKE_OK | LIFT_DOWN_OK)
    now = 1.0
    fb = Feedback(now, IDLE, 0)
    p = _flat_pose(journey, now, journey.option.route)
    # ARM: select first feasible option -> GOAL
    journey.tick(now, p, fb, bits)
    history = []
    if journey.phase != "GOAL":
        raise RuntimeError(f"Journey did not select on ARM: {journey.phase} {journey.reason}")
    token = journey.sent()
    journey.accepted(token, True, now + .01)
    journey.arrived(token, "success", now + .02)
    history.append([journey.leg, journey.option.name, "selected"])
    if fault_after_selection:
        # CHECK + controller WAIT is exactly the Journey fallback gate.  We simulate
        # a WAIT-time cloud_timeout instead of waiting for the real terrain to starve.
        if journey.phase != "CHECK" or journey.controller.phase != "WAIT":
            raise RuntimeError(f"fallback gate unavailable: {journey.phase}/{journey.controller.phase}")
        journey.fallback(now + .03, fault_after_selection)
        t = now + .04
        for _ in range(40):
            p2 = _flat_pose(journey, t, journey.option.route)
            journey.tick(t, p2, Feedback(t, IDLE, 0), bits)
            if journey.phase == "GOAL":
                break
            if journey.phase == "FAULT":
                raise RuntimeError(f"fallback failed: {journey.reason}")
            t += .05
        if journey.phase != "GOAL":
            raise RuntimeError(f"fallback did not select: {journey.phase} {journey.reason}")
        token = journey.sent()
        journey.accepted(token, True, t + .01)
        journey.arrived(token, "success", t + .02)
        history.append([journey.leg, journey.option.name, "fallback"])
        t_cur = t + .04
    else:
        t_cur = now + .04
    # observe nominal support and settle the controller's staging WAIT → SEGMENT
    _enter_segment(journey, t_cur, bits)
    return {"selected": journey.option.name, "token": journey.token, "phase": journey.phase,
            "history": history, "fallback": any(h[2] == "fallback" for h in history),
            "capability": capability, "policy": policy,
            "controller_phase": journey.controller.phase}

def run_entry_decision(seed=7, policy="ramp_first", capability=True,
                       fault_after_selection: Optional[str] = None):
    """Choose entry with Journey, then execute the chosen controller in MuJoCo full field."""
    dec = choose_entry(policy, capability, fault_after_selection)
    if dec["selected"] == "ramp":
        from .integrated_loop import run_integrated
        exec_res = run_integrated(seed=seed, world="competition",
                                  route_config=str(_livo_root / "ros/meic_livo/config/ramp.nuwa_v4_field_red.yaml"),
                                  trace=[])
    elif dec["selected"] == "stairs":
        from .stairs_loop import run_stairs
        exec_res = run_stairs(seed=seed, max_time_s=40)
    else:  # pragma: no cover
        raise RuntimeError(dec["selected"])
    return {**dec, "exec_outcome": exec_res["outcome"], "exec_reason": exec_res.get("reason", ""),
            "exec_phase": exec_res["phase"], "exec_result": exec_res}
