"""One survey-based stair or ledge traversal. The MCU owns all lift actuators."""
from dataclasses import dataclass
import math

import numpy as np
import yaml

from .calibration import wrap
from .protocol import Drive, Flag, IDLE, RUNNING, SUCCEEDED
from .ramp import Centreline, Traversal, ZERO


def load_steps(path, section, live=False, *, down=False, training=False):
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    checked = [cfg.pop(key, False) for key in ("surveyed", "mechanism_verified", "descent_verified")]
    if section not in ("entry", "upper"):
        raise ValueError("Select entry or upper")
    if down and section == "entry" and not training:
        raise ValueError("No ground return in match mode")
    if live and any(v is not True for v in checked[:3 if down else 2]):
        raise ValueError("Verify the surveyed route, lift, controlled descent and hold before enabling UART")
    sections = cfg.pop("sections")
    return StepRoute(section=section, down=down, **cfg, **sections[section])


@dataclass
class StepRoute(Centreline):
    section: str
    down: bool
    frame: str
    base_frame: str
    cloud_topic: str
    first_edge: list
    surfaces: list
    width: float
    trigger: float
    up_speed: float
    down_speed: float
    length: float
    breadth: float
    height: float
    base_z: float
    uncertainty: float
    reaction_s: float
    brake_mps2: float

    def __post_init__(self):
        if (self.section not in ("entry", "upper") or len(self.first_edge) != 4
                or not all(isinstance(v, str) and v.strip() for v in (self.frame, self.base_frame, self.cloud_topic))
                or self.frame == self.base_frame):
            raise ValueError("Invalid section or coordinate frame")
        entry = self.section == "entry"
        expected = [(0., .15), (.30, .30), (.60, .45), (.90, .60)] if entry else [(0., .30)]
        if len(self.surfaces) != len(expected) or any(len(pair) != 2 for pair in self.surfaces):
            raise ValueError("Include all treads and the final landing")
        values = [*self.first_edge, *[x for pair in self.surfaces for x in pair],
                  self.width, self.trigger, self.up_speed, self.down_speed, self.length, self.breadth,
                  self.height, self.base_z, self.uncertainty, self.reaction_s, self.brake_mps2]
        if not all(type(v) in (float, int) and math.isfinite(v) for v in values):
            raise ValueError("Invalid stair measurement")
        if self.surfaces[0][0] != 0 or np.max(np.abs(np.subtract(self.surfaces, expected))) > .025:
            raise ValueError("Profile inconsistent with selected competition route")
        self.edges, self.levels = np.array(self.surfaces, dtype=float).T
        self.run = float(self.edges[-1])
        self.finish = self.run + .50
        self.heading = self.first_edge[3]
        self.origin = np.array(self.first_edge[:3], dtype=float)
        self.staging = .51 if self.down else 1.
        self.flag = Flag.STAIRS if entry else Flag.LEDGE
        self.speed = self.up_speed
        if self.down:
            # Forward travel from the upper edge. Heights are relative to that landing.
            self.origin[:2] += self.run*np.array([math.cos(self.heading), math.sin(self.heading)])
            self.origin[2] += self.levels[-1]
            self.heading = wrap(self.heading + math.pi)
            self.edges = self.run-self.edges[::-1]
            self.levels = np.r_[0., self.levels[:-1]][::-1]-self.levels[-1]
            self.flag = Flag.STAIRS_DOWN if entry else Flag.LEDGE_DOWN
            self.speed = self.down_speed
        self.goal_z = self.origin[2] + self.levels[-1]
        c, sn = math.cos(self.heading), math.sin(self.heading)
        self.axes = np.array([[c, sn], [-sn, c]])
        self.half = self.width/2 - .10
        if not (.90 <= self.width <= 1.05 and .02 <= self.uncertainty <= .08
                and .35 <= self.reaction_s <= .8 and .2 <= self.brake_mps2 <= 1.
                and .2 <= self.length <= .80 and .2 <= self.breadth
                and 0 <= self.base_z <= self.height <= 1.6 and self.height > 0
                and .05 <= self.up_speed <= (.14 if entry else .10)
                and .04 <= self.down_speed <= min(self.up_speed, .09)
                and self.breadth/2 + self.uncertainty + .04 <= self.half
                and self.length/2 + self.uncertainty + .075 <= self.trigger <= (.46 if self.down else .60)
                and self.length/2 + self.uncertainty + .085 <= .50):
            raise ValueError("Insufficient clearance or invalid speed/geometry")

    def surface(self, s):
        i = np.searchsorted(self.edges, s, side="right")
        return self.origin[2] + np.take(np.r_[0., self.levels], i)


@dataclass(frozen=True)
class Feedback:
    stamp: float
    status: int = IDLE
    echo: int = 0


class StepsTerrain:
    """Five lateral lanes per tread and three rows on the landing."""
    def __init__(self, route):
        self.r = route
        self.rows = np.r_[route.edges, route.run+.30, route.run+.60]
        self.last = np.full((len(self.rows), 5), -np.inf)
        self.seen = np.full_like(self.last, -np.inf)
        self.stamp = self.hazard = -math.inf
        self.missing = self.seen.size

    def observe(self, stamp, points):
        if not math.isfinite(stamp) or stamp <= max(0., self.stamp):
            return
        r = self.r
        xyz = points[np.isfinite(points).all(axis=1)]
        s, y = ((xyz[:, :2]-r.origin[:2]) @ r.axes.T).T
        area = (s >= -r.staging) & (s <= r.run+1.0) & (np.abs(y) < r.half)
        if not area.any():
            return
        s, y, z = s[area], y[area], xyz[area, 2]
        dz = z - r.surface(s)
        # Returns on a vertical face may fall on either side of the surveyed break.
        i = np.searchsorted(r.edges, s+.04, side="right") - 1
        face = (i >= 0) & (np.abs(r.edges[i]-s) <= .04)
        before, after = r.surface(s-.045), r.surface(s+.045)
        face &= (z >= np.minimum(before, after)-.04) & (z <= np.maximum(before, after)+.04)
        if np.any(~face & ((dz < -.055) | ((dz > .055) & (dz < r.height+.25)))):
            self.hazard = stamp
        ok = ~face & (s >= 0) & (s < r.run+.90) & (np.abs(dz) <= .035)
        if not ok.any():
            return
        self.stamp = stamp
        row = np.searchsorted(self.rows, s[ok], side="right")-1
        col = np.clip(np.floor((y[ok]/r.half + 1)*2.5).astype(int), 0, 4)
        hit = np.unique(row*5+col)
        twice = hit[stamp-self.last.flat[hit] <= .22]
        self.seen.flat[twice] = stamp
        self.last.flat[hit] = stamp

    def risk(self, now, s, inspect):
        if now-self.hazard <= 2.:
            return "unexpected_surface"
        if not 0 <= now-self.stamp <= .16:
            return "cloud_timeout"
        # Surfaces passing into the near blind zone must have been inspected before approach.
        age = now-self.seen if inspect else now-self.seen[self.rows >= s+.65]
        self.missing = int((age > (.40 if inspect else .55)).sum())
        if self.missing:
            return "missing_tread_or_landing" if inspect else "lost_support"
        return ""


class Stairs(Traversal):
    def __init__(self, route):
        super().__init__(route, StepsTerrain(route))
        self.request_at = self.ack_at = None

    def stable_for(self, now, ok, duration):
        if not ok:
            self.stable = None
        elif self.stable is None:
            self.stable = now
        elif now-self.stable >= duration:
            self.stable = None
            return True
        return False

    def drive(self, p, speed, flag):
        limit = .023 if flag == self.r.flag else .045
        correction = float(np.clip(-1.5*p.y, -limit, limit))
        c, sn = math.cos(p.yaw), math.sin(p.yaw)
        vx = speed*c + correction*sn
        return Drive(max(0., vx) if flag == self.r.flag else vx, correction*c - speed*sn, flag)

    def tick(self, now, p, fb, ready=True):
        if self.phase in ("DONE", "FAULT"):
            return ZERO
        dt = .02 if self.previous_time is None else now-self.previous_time
        self.previous_time = now
        if not math.isfinite(now) or not 0 < dt <= .10:
            return self.unavailable("clock_or_control_timeout")
        if not ready or fb is None or not 0 < fb.stamp <= now or now-fb.stamp > .15:
            return self.unavailable("no_permission")
        if (p is None or not all(math.isfinite(x) for x in vars(p).values())
                or not 0 < p.stamp <= now or now-p.stamp > .12):
            return self.unavailable("pose_timeout")
        r, s = self.r, p.s
        if self.phase == "WAIT" and (abs(s+r.staging) > (.035 if r.down else .08)
                                     or abs(p.y) > .07 or abs(p.yaw) > .11):
            return self.unavailable("outside_staging_pose")
        vel = self.motion(p)
        if vel is None:
            return self.unavailable("pose_jump")
        vx, vy, wz = vel
        ref = self.history[0]
        vz = (p.z-ref.z)/(p.stamp-ref.stamp) if p.stamp-ref.stamp >= .065 else 0.
        if abs(p.roll) > .10 or abs(p.pitch) > .62 or abs(p.yaw) > .135:
            return self.stop("attitude")
        if vx < -.045 or vx > .22 or abs(vy) > .11 or abs(vz) > .66 or abs(wz) > .32:
            return self.stop("slip_or_overspeed")
        hx = r.length/2 + r.height*abs(math.sin(p.pitch))
        hy = r.breadth/2 + r.height*abs(math.sin(p.roll))
        swing = math.sin(abs(p.yaw)+abs(wz)*r.reaction_s)
        front = hx+hy*swing
        self.margin = float(r.width/2-abs(p.y)-hy-hx*swing-r.uncertainty-r.stopping(abs(vy)))
        if self.margin < .10:
            return self.stop("side_clearance")
        if (s + front + r.stopping(max(vx, 0.)) + r.uncertainty + .04 >= r.run + 1.
                or s < -r.staging-.10
                or (r.down and s-front-r.uncertainty-r.stopping(max(-vx, 0.)) < -.96)):
            return self.stop("end_clearance")
        risk = self.terrain.risk(now, s, self.phase in ("WAIT", "ALIGN"))
        if risk:
            return self.unavailable(risk)
        self.reason = ""
        quiet = max(abs(vx), abs(vy), abs(vz), abs(wz)) < .028
        aligned = abs(p.y) <= .014 and abs(p.yaw) <= .021
        floor = p.z - r.base_z
        if self.phase in ("WAIT", "ALIGN", "APPROACH"):
            if fb.status != IDLE or fb.echo:
                return self.unavailable("stale_ack")
            if abs(floor-r.origin[2]) > .045 or abs(p.pitch) > .055:
                return self.stop("wrong_start_floor")
            if s+front+r.uncertainty+r.stopping(max(0., vx)) > -.035:
                return self.stop("approach_too_close")
        if self.phase == "WAIT":
            if not self.stable_for(now, quiet, .32):
                return ZERO
            self.phase, self.since = "ALIGN", now
        if now-self.since > 50:
            return self.stop("timeout")
        if self.phase == "ALIGN":
            if now-self.since > 5.:
                return self.stop("align_timeout")
            if not self.stable_for(now, aligned and quiet, .24):
                if abs(p.yaw) > .012:
                    return Drive(flag=Flag.TURN_RIGHT if p.yaw > 0 else Flag.TURN_LEFT)
                return self.drive(p, 0., Flag.DRIVE) if abs(p.y) > .004 else ZERO
            self.phase = "APPROACH"
        if abs(p.y) > .045 or abs(p.yaw) > .065:
            return self.stop("off_centre")
        if self.phase == "APPROACH":
            distance = -r.trigger-s
            if distance < -.018 or now-self.since > 16.:
                return self.stop("missed_trigger")
            if distance > .010:
                self.stable = None
                return self.drive(p, min(.13, max(.028, distance*1.45)), Flag.DRIVE)
            if not self.stable_for(now, quiet and aligned, .30):
                return ZERO
            self.phase, self.request_at = "REQUEST", now
        if self.phase == "REQUEST":
            if now-self.request_at > .8:
                return self.stop("ack_timeout")
            if abs(s+r.trigger) > .028 or not aligned:
                return self.stop("trigger_drift")
            if fb.status == IDLE and not fb.echo:
                return Drive(flag=r.flag)
            if fb.status != RUNNING or fb.echo != r.flag or fb.stamp <= self.request_at:
                return self.stop("unexpected_ack")
            self.phase, self.ack_at, self.progress_at, self.progress = "CROSS", now, now, s
        if self.phase == "CROSS":
            if fb.echo != r.flag or fb.status not in (RUNNING, SUCCEEDED):
                return self.stop("mechanism_failure")
            back, ahead = r.surface(s-front), r.surface(s+.55)
            if floor < min(back, ahead)-.085 or floor > max(back, ahead)+.12:
                return self.stop("height_mismatch")
            if s > self.progress + .022:
                self.progress, self.progress_at = s, now
            if now-self.progress_at > 5.:
                return self.stop("stalled")
            distance = r.finish-s
            if distance < -.045:
                return self.stop("landing_overshoot")
            if fb.status == RUNNING:
                speed = min(r.speed, max(.025, distance*1.15))
                return self.drive(p, speed, r.flag) if distance > .012 else Drive(flag=r.flag)
            if fb.stamp <= self.ack_at:
                return self.stop("stale_ack")
            self.phase = "SETTLE"
        if self.phase == "SETTLE":
            if (abs(floor-r.goal_z) > .040 or abs(s-r.finish) > .050
                    or s-front < r.run+r.uncertainty+.025 or abs(p.pitch) > .055
                    or abs(p.roll) > .055 or abs(p.y) > .030 or abs(p.yaw) > .040):
                return self.stop("landing_unconfirmed")
            if (fb.status, fb.echo) not in ((IDLE, 0), (SUCCEEDED, r.flag)):
                return self.stop("mechanism_failure")
            if self.stable_for(now, quiet, .4):
                self.phase = "DONE"
        return ZERO
