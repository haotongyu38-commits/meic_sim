"""Select directed terrain segments. A Nav2 goal is only for the flat staging pose."""
from dataclasses import dataclass
import math
from pathlib import Path

import yaml

from .calibration import wrap
from .protocol import (Flag, BRAKE_OK, LIFT_UP_OK, LIFT_DOWN_OK, IDLE, HOLDING,
                       ESTOP, READY)
from .ramp import Ramp, ZERO, load_route
from .stairs import Stairs, StepRoute, load_steps

POLICIES = {
    "ramp_first": (("ramp", "stairs"), ("ramp", "stairs")),
    "stairs_first": (("stairs", "ramp"), ("stairs", "ramp")),
    "ramp_up_stairs_down": (("ramp",), ("stairs",)),
    "stairs_up_ramp_down": (("stairs",), ("ramp",)),
}
LEVELS = {"entry_up": (0, 1), "entry_down": (1, 0), "upper_up": (1, 2), "upper_down": (2, 1)}
# Switching is allowed only before the first alignment command, at rest on a flat surface.
BLOCKED = {"unknown_support", "missing_tread_or_landing", "step_drop_obstacle",
           "unexpected_surface", "cross_slope", "abrupt_grade"}


@dataclass(frozen=True)
class Option:
    name: str
    route: object

    def controller(self):
        return Stairs(self.route) if isinstance(self.route, StepRoute) else Ramp(self.route)

    @property
    def required(self):
        if self.name == "ramp":
            return BRAKE_OK
        return BRAKE_OK | (LIFT_DOWN_OK if self.route.down else LIFT_UP_OK)

    @property
    def flag(self):
        if self.name == "ramp":
            return Flag.RAMP_DOWN if self.route.down else Flag.RAMP_UP
        return self.route.flag


def load_plan(path, live=False):
    path = Path(path)
    with path.open(encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    profile, policy, legs = cfg["profile"], cfg["policy"], cfg["itinerary"]
    if profile not in ("match", "training") or policy not in POLICIES:
        raise ValueError("Unknown route profile or policy")
    if not isinstance(legs, list) or not legs or not all(leg in LEVELS for leg in legs):
        raise ValueError("Provide an ordered list of entry_up, upper_up, upper_down, entry_down")
    if profile == "match" and "entry_down" in legs:
        raise ValueError("V4 §4.3.2: use training for return to ground")
    if any(LEVELS[a][1] != LEVELS[b][0] for a, b in zip(legs, legs[1:])):
        raise ValueError("Disconnected floor transitions")
    if live and cfg["nav2_keepouts_verified"] is not True:
        raise ValueError("Verify flat Nav2 keepouts, velocity source and staging goals first")
    enabled = cfg["enabled"]
    if (set(enabled) != {"ramp", "stairs", "upper"}
            or not all(type(v) is bool for v in [*enabled.values(), cfg["loaded_upper_verified"]])):
        raise ValueError("Use explicit boolean route switches")
    if not all(isinstance(cfg[k], str) and cfg[k].strip() for k in ("nav_action", "nav_twist_topic")):
        raise ValueError("Nav2 action and exclusive topic required")
    choices = []
    frames = set()
    heights = {}
    envelopes = set()
    for leg in legs:
        down = leg.endswith("_down")
        names = ("upper",) if leg.startswith("upper") else POLICIES[policy][int(down)]
        options = []
        for name in names:
            if not enabled[name]:
                continue
            if name == "ramp":
                route = load_route(path.parent / cfg["ramp_file"], "down" if down else "up",
                                   training=profile == "training", live=live)
            else:
                route = load_steps(path.parent / cfg["stairs_file"], "upper" if name == "upper" else "entry",
                                   down=down, training=profile == "training", live=live)
            envelopes.add((route.length, route.breadth, route.height))
            frames.add((route.frame, route.base_frame, route.cloud_topic, route.base_z))
            for level, z in zip(LEVELS[leg], (route.origin[2], route.surface(route.run))):
                if abs(heights.setdefault(level, z)-z) > .04:
                    raise ValueError("Inconsistent floor elevations across routes")
            options.append(Option(name, route))
        if not options:
            raise ValueError(f"No enabled route for {leg} with {policy}")
        choices.append(options)
    if live and len(envelopes) != 1:
        raise ValueError("Use one measured maximum envelope for all selected routes")
    if len(frames) != 1:
        raise ValueError("Routes must share field, base, point cloud and TF height")
    return Plan(cfg, choices)


@dataclass
class Plan:
    cfg: dict
    choices: list


class Journey:
    """One mission. An error after committing to a crossing never causes replanning."""
    def __init__(self, plan):
        self.plan = plan
        self.index = self.attempt = self.token = 0
        self.phase, self.reason = "ARM", ""
        self.option = plan.choices[0][0]
        self.controller = self.option.controller()
        self.since = self.last = self.still = self.anchor = None
        self.loaded = self.nav_pose = None
        self.history = []

    @property
    def leg(self):
        return self.plan.cfg["itinerary"][self.index]

    def stop(self, reason):
        if self.phase not in ("DONE", "FAULT"):
            self.phase, self.reason = "FAULT", reason
            self.controller.stop(reason)
        return ZERO

    def select(self, now, bits):
        if self.phase not in ("ARM", "HOLD", "RETRY"):
            return
        self.loaded = bool(bits & HOLDING)
        if self.loaded and (not self.leg.startswith("upper") or not self.plan.cfg["loaded_upper_verified"]):
            return self.stop("unverified_load")
        candidates = self.plan.choices[self.index]
        for i in range(self.attempt, len(candidates)):
            option = candidates[i]
            if bits & option.required != option.required:
                self.history.append([self.leg, option.name, "capability_missing"])
                continue
            self.attempt, self.option, self.controller = i, option, option.controller()
            self.token += 1
            self.phase, self.reason, self.since = "GOAL", "", now
            self.still = self.anchor = self.nav_pose = None
            return
        self.stop("no_usable_route")

    def fallback(self, now, reason):
        if self.phase not in ("PENDING", "NAV", "CHECK") or self.controller.phase != "WAIT":
            return self.stop(reason)
        self.history.append([self.leg, self.option.name, reason])
        self.attempt += 1
        if self.attempt >= len(self.plan.choices[self.index]):
            return self.stop(reason)
        self.phase, self.since, self.reason = "RETRY", now, reason
        self.still = self.anchor = None
        return ZERO

    def sent(self):
        if self.phase != "GOAL":
            raise RuntimeError("No new approach goal")
        self.phase = "PENDING"
        return self.token

    def accepted(self, token, accepted, now):
        if token != self.token or self.phase != "PENDING":
            return False
        if not accepted:
            self.fallback(now, "goal_rejected")
            return False
        self.phase, self.since = "NAV", now
        return True

    def arrived(self, token, result, now):
        if token != self.token or self.phase != "NAV":
            return
        if result == "aborted":
            self.fallback(now, "nav_aborted")
        elif result != "success":
            self.stop("nav_cancelled")
        else:
            self.phase, self.since = "CHECK", now
            # No point collected on the way to the staging area can open the gate.
            self.controller = self.option.controller()

    def flat(self, p, floor):
        return (abs(p.z-self.option.route.base_z-floor) <= .05
                and max(abs(p.roll), abs(p.pitch)) <= .075)

    def guarded_nav(self, p, cmd):
        # Additional guard for the selected entrance. The rest of the field,
        # including the other drops, must be excluded in the Nav2 costmaps.
        r = self.option.route
        speed = math.hypot(cmd.vx, cmd.vy)
        if not math.isfinite(speed) or speed > .240001:
            return self.stop("nav_overspeed")
        v = speed
        if self.nav_pose:
            prev = self.nav_pose
            dt = p.stamp-prev.stamp
            ds = math.hypot(p.s-prev.s, p.y-prev.y)
            if dt < 0 or dt > .15 or (dt == 0 and p != prev) or ds > .018+.42*dt:
                return self.stop("nav_pose_jump")
            if dt > .001:
                v = max(v, max(0., ds-.008)/dt)
        self.nav_pose = p
        if -1.4 <= p.s <= r.run+.10 and abs(p.y) <= r.width/2+math.hypot(r.length, r.breadth)/2:
            front = (abs(math.cos(p.yaw))*r.length/2 + abs(math.sin(p.yaw))*r.breadth/2
                     + r.height*math.sin(max(abs(p.pitch), abs(p.roll))))
            if p.s+front+r.uncertainty+r.stopping(v) >= -.015:
                return self.stop("nav_edge_guard")
        return cmd

    def at_rest(self, now, p):
        if (self.anchor is None or math.dist((p.s, p.y, p.z), (self.anchor.s, self.anchor.y, self.anchor.z)) > .008
                or abs(wrap(p.yaw-self.anchor.yaw)) > .015):
            self.still, self.anchor = now, p
        return now-self.still >= .55

    def tick(self, now, p, fb, bits, nav_cmd=ZERO, cloud_fresh=True):
        if self.phase in ("FAULT", "DONE"):
            return ZERO
        if not math.isfinite(now) or (self.last is not None and not 0 < now-self.last <= .10):
            return self.stop("control_timeout")
        self.last = now
        if (fb is None or not 0 < fb.stamp <= now or now-fb.stamp > .15
                or bits & (READY | BRAKE_OK | ESTOP) != READY | BRAKE_OK):
            return self.stop("permission_lost")
        if self.phase == "ARM":
            if fb.status != IDLE or fb.echo:
                return self.stop("mcu_not_idle")
            self.select(now, bits)
            return ZERO
        opt, c = self.option, self.controller
        r = opt.route
        if self.loaded != bool(bits & HOLDING) or bits & opt.required != opt.required:
            return self.stop("load_or_capability_changed")
        if (p is None or not all(map(math.isfinite, vars(p).values()))
                or not 0 < p.stamp <= now or now-p.stamp > .12):
            return self.stop("pose_timeout")
        age = now-self.since
        if self.phase not in ("SEGMENT", "HOLD") and (fb.status != IDLE or fb.echo):
            return self.stop("unexpected_action")
        if self.phase in ("RETRY", "HOLD"):
            if self.phase == "HOLD" and (abs(p.s-r.run-.50) > .055 or abs(p.y) > .035
                                         or abs(p.yaw) > .05 or max(abs(p.roll), abs(p.pitch)) > .06):
                return self.stop("landing_drift")
            floor = r.surface(r.run) if self.phase == "HOLD" else r.origin[2]
            if age > 3. or not self.flat(p, floor) or not cloud_fresh:
                return self.stop("handover_failed")
            if self.at_rest(now, p) and fb.status == IDLE and not fb.echo:
                if self.phase == "HOLD":
                    if self.index+1 == len(self.plan.choices):
                        self.phase = "DONE"
                        return ZERO
                    self.index += 1
                    self.attempt = 0
                self.select(now, bits)
            return ZERO
        if self.phase in ("GOAL", "PENDING", "NAV"):
            if age > (65. if self.phase == "NAV" else 5.):
                return self.stop("nav_timeout")
            if not self.flat(p, r.origin[2]) or not cloud_fresh:
                return self.stop("flat_approach_invalid")
            if self.phase != "NAV":
                return ZERO
            if nav_cmd.flag not in (Flag.STOP, Flag.DRIVE, Flag.TURN_LEFT, Flag.TURN_RIGHT):
                return self.stop("invalid_nav_command")
            return self.guarded_nav(p, nav_cmd)
        if isinstance(c, Ramp) and (fb.status != IDLE or fb.echo):
            return self.stop("unexpected_action")
        cmd = c.tick(now, p, fb) if isinstance(c, Stairs) else c.tick(now, p)
        if c.phase == "FAULT":
            return self.stop(c.reason)
        if c.phase == "WAIT":
            if age > 3.5:
                if c.reason in BLOCKED and cloud_fresh:
                    return self.fallback(now, c.reason)
                return self.stop(c.reason or "start_timeout")
        elif c.phase == "DONE":
            self.history.append([self.leg, opt.name, "done"])
            self.phase, self.since, self.still, self.anchor = "HOLD", now, None, None
        else:
            self.phase = "SEGMENT"
        return cmd
