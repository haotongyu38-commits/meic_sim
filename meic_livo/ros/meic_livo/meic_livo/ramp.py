"""Single surveyed ramp. ROS and the physics test runner use this same controller."""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np
import yaml

from .calibration import wrap

from .protocol import Drive, Flag

ZERO = Drive()


@dataclass(frozen=True)
class Pose:
    stamp: float
    s: float       # Horizontal distance along the direction of travel from the near break
    y: float       # Positive to the left of travel
    z: float       # Height of base_link in the field
    yaw: float     # Relative to the direction of travel
    pitch: float   # Nose up is positive here, extracted from the first column of R
    roll: float


def load_route(path, direction, training=False, live=False):
    with open(path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    if direction not in ("up", "down") or (direction == "down" and not training):
        raise ValueError("Descent is only available in the training profile")
    if live and (cfg.get("surveyed") is not True or cfg.get("brake_verified") is not True):
        raise ValueError("Survey the route and verify braking / slope hold before enabling UART")
    return Route(**{k: v for k, v in cfg.items() if k not in ("surveyed", "brake_verified")},
                 down=direction == "down")


class Centreline:
    """Coordinates along and to the left of the direction of travel."""
    staging = .51

    def path(self):
        samples = [-self.staging, 0., self.run, self.run+.50]
        if hasattr(self, "edges"):
            samples = [-self.staging, -self.trigger]
            for e in self.edges:
                samples.extend((e-.002, e))
            samples.append(self.run+.50)
        return [(float(x), float(y), float(self.surface(s)), self.heading)
                for s in samples for x, y in [self.origin[:2] + self.axes[0]*s]]

    def stopping(self, v):
        return self.reaction_s * v + v*v / (2 * self.brake_mps2)

    def pose(self, stamp, xyz, rot):
        s, y = self.axes @ (xyz[:2] - self.origin[:2])
        return Pose(stamp, float(s), float(y), float(xyz[2]),
                    wrap(math.atan2(rot[1, 0], rot[0, 0]) - self.heading),
                    math.asin(max(-1., min(1., float(rot[2, 0])))),
                    math.atan2(rot[2, 1], rot[2, 2]))


@dataclass
class Route(Centreline):
    frame: str
    base_frame: str
    cloud_topic: str
    bottom: list
    top: list
    width: float
    length: float
    breadth: float
    height: float
    base_z: float
    wheelbase: float
    uncertainty: float
    reaction_s: float
    brake_mps2: float
    up_mps: float
    down_mps: float
    down: bool

    def __post_init__(self):
        if (len(self.bottom) != 3 or len(self.top) != 3 or
                not all(isinstance(v, str) and v.strip() for v in
                        (self.frame, self.base_frame, self.cloud_topic)) or self.frame == self.base_frame):
            raise ValueError("Invalid survey or frame names")
        fields = [*self.bottom, *self.top, self.width, self.length, self.breadth, self.height,
                  self.base_z, self.wheelbase, self.uncertainty, self.reaction_s, self.brake_mps2,
                  self.up_mps, self.down_mps]
        if not all(type(v) in (float, int) and math.isfinite(v) for v in fields):
            raise ValueError("Non-finite or non-numeric ramp configuration")
        start, end = (self.top, self.bottom) if self.down else (self.bottom, self.top)
        self.origin = np.array(start, dtype=float)
        dx, dy, self.rise = np.array(end) - self.origin
        self.run = math.hypot(dx, dy)
        self.heading = math.atan2(dy, dx)
        self.speed = self.down_mps if self.down else self.up_mps
        self.limit = self.width / 2 - 0.10  # reserve an unswept strip on each edge
        if not (3.25 <= self.run <= 3.70 and 0.52 <= self.top[2]-self.bottom[2] <= 0.68
                and 0.90 <= self.width <= 1.05 and 0.02 <= self.uncertainty <= 0.08
                and 0.20 <= self.breadth and self.breadth/2 + self.uncertainty + 0.04 <= self.limit
                and 0.20 <= self.wheelbase < self.length and self.length/2 + self.uncertainty <= 0.39
                and 0 <= self.base_z <= self.height <= 1.6 and self.height > 0
                and 0.35 <= self.reaction_s <= 0.8 and 0.2 <= self.brake_mps2 <= 1.0
                and 0.15 <= self.up_mps <= 0.35 and 0.15 <= self.down_mps <= 0.25
                and self.stopping(self.speed) <= 0.32):
            raise ValueError("Unsupported grade, clearance, footprint or braking limits")
        self.axes = np.array([[dx, dy], [-dy, dx]]) / self.run

    def surface(self, s):
        return self.origin[2] + self.rise * np.clip(s / self.run, 0, 1)


class Terrain:
    """Observed heights, fresh support and hazards. A survey never fills an empty cell."""
    def __init__(self, route):
        self.r = route
        self.ds = route.run / round(route.run / 0.10)
        self.rows = round(route.run / self.ds) + 9
        self.centres = (np.arange(self.rows) + 0.5)*self.ds
        shape = (self.rows, 8)
        self.z = np.full(shape, np.nan)
        self.last = np.full(shape, -np.inf)
        self.support = np.full(shape, -np.inf)
        self.danger = np.full(shape, -np.inf)
        self.stamp = self.entry_danger = -math.inf
        self.missing = 0

    def observe(self, stamp, points):
        if not math.isfinite(stamp) or stamp <= self.stamp or stamp <= 0:
            return
        r = self.r
        finite = points[np.isfinite(points).all(axis=1)]
        s, y = ((finite[:, :2] - r.origin[:2]) @ r.axes.T).T
        entry = (s >= -.24) & (s < 0) & (np.abs(y) < r.limit)
        if entry.any():
            dz = finite[entry, 2] - r.origin[2]
            if ((dz < -.055) | ((dz > .055) & (dz < r.height+.12))).any():
                self.entry_danger = stamp
        inside = (s >= 0) & (s < self.rows*self.ds) & (np.abs(y) < r.limit)
        if not inside.any():
            return
        self.stamp = stamp
        s, y, z = s[inside], y[inside], finite[inside, 2]
        idx = (np.floor(s/self.ds).astype(int)*8 +
               np.clip(np.floor(4*y/r.limit).astype(int) + 4, 0, 7))
        dz = z - r.surface(s)
        bad = (dz < -0.055) | ((dz > 0.055) & (dz < r.height + 0.12))
        # One contradictory return is enough to withhold permission, even if the
        # cell also contains a valid floor return. Do not average a drop and a step.
        self.danger.flat[idx[bad]] = stamp
        good = np.abs(dz) <= 0.035
        counts = np.bincount(idx[good], minlength=self.z.size)
        sums = np.bincount(idx[good], weights=z[good], minlength=self.z.size)
        hits = np.flatnonzero(counts)
        repeated = hits[stamp - self.last.flat[hits] <= 0.22]
        self.support.flat[repeated] = stamp
        self.last.flat[hits] = stamp
        self.z.flat[hits] = sums[hits] / counts[hits]

    def window(self, now, s, front):
        band = ((self.centres + self.ds/2 >= max(0., s + front - 0.04))
                & (self.centres - self.ds/2 <= s + 0.84))
        ttl = np.where(self.centres[band,None] > s + .60, .32, 2.1)
        return band, now-self.support[band] > ttl, now-self.danger[band] <= 2.5

    def diagnostics(self, now, s):
        """Return detached cell status for visualization only."""
        band, missing, danger = self.window(now, s, self.r.length/2)
        stale = not 0 <= now-self.stamp <= .16
        state = np.where(danger, 2, np.where(missing | stale, 0, 1))
        return dict(s=self.centres[band].tolist(), ds=self.ds, cells=state.tolist(),
                    z=self.z[band].copy(), stale=stale,
                    entry_blocked=bool(s < 0 and now-self.entry_danger <= 2.5))

    def check(self, now, s, front):
        if not 0 <= now - self.stamp <= 0.16:
            return "cloud_timeout"
        band, missing, danger = self.window(now, s, front)
        if not band.any():
            return "outside_terrain"
        if ((s < 0 and now-self.entry_danger <= 2.5) or
                danger.any()):
            return "step_drop_obstacle"
        self.missing = int(np.count_nonzero(missing))
        if self.missing:
            return "unknown_support"
        heights = self.z[band]
        if (np.ptp(heights, axis=1) > 0.046).any():
            return "cross_slope"
        if (np.abs(np.diff(heights, axis=0)) > .052).any():
            return "abrupt_grade"
        return ""


class Traversal:
    """One shot. A fault never restarts on fresh frames or a returning ready bit."""
    def __init__(self, route, terrain):
        self.r = route
        self.terrain = terrain
        self.phase, self.reason = "WAIT", ""
        self.history = deque(maxlen=32)
        self.previous_time = self.progress_at = self.since = None
        self.progress = -math.inf
        self.speed = 0.
        self.margin = None
        self.stable = None

    def stop(self, reason):
        if self.phase not in ("FAULT", "DONE"):
            self.phase, self.reason = "FAULT", reason
        self.speed = 0.
        return ZERO

    def unavailable(self, reason):
        if self.phase == "WAIT":
            self.stable = None
            self.history.clear()
            self.reason = reason
            return ZERO
        return self.stop(reason)

    def motion(self, p):
        if self.history:
            last = self.history[-1]
            dt = p.stamp - last.stamp
            if dt < 0 or (dt == 0 and last != p) or dt > 0.13:
                return None
            if (math.dist((last.s, last.y, last.z), (p.s, p.y, p.z)) > 0.012 + dt*0.62
                    or abs(wrap(p.yaw - last.yaw)) > 0.025 + dt*0.55):
                return None
            if dt == 0:
                p = last
            else:
                self.history.append(p)
        else:
            self.history.append(p)
        while len(self.history) > 2 and p.stamp - self.history[1].stamp >= 0.10:
            self.history.popleft()
        ref = self.history[0]
        dt = p.stamp - ref.stamp
        if dt < 0.065:
            return (0., 0., 0.)
        return ((p.s - ref.s) / dt, (p.y - ref.y) / dt, wrap(p.yaw - ref.yaw) / dt)



class Ramp(Traversal):
    def __init__(self, route):
        super().__init__(route, Terrain(route))

    def tick(self, now, p, ready=True):
        if self.phase in ("FAULT", "DONE"):
            return ZERO
        dt = 0.02 if self.previous_time is None else now - self.previous_time
        self.previous_time = now
        if not math.isfinite(now) or not 0 < dt <= 0.10:
            return self.unavailable("control_timeout")
        if not ready:
            return self.unavailable("not_ready")
        if (p is None or not all(map(math.isfinite, vars(p).values())) or
                p.stamp <= 0 or not 0 <= now - p.stamp <= 0.12):
            return self.unavailable("pose_timeout")
        velocity = self.motion(p)
        if velocity is None:
            return self.unavailable("pose_jump")
        vx, vy, wz = velocity
        r, s = self.r, p.s
        if self.phase == "WAIT" and not (-0.56 <= s <= -0.46 and abs(p.y) <= 0.065
                                         and abs(p.yaw) <= 0.11):
            return self.unavailable("outside_staging_pose")
        if abs(p.roll) > 0.095 or abs(p.pitch) > 0.25 or abs(p.yaw) > 0.14:
            return self.stop("attitude")
        rear_z, front_z = r.surface(s-r.wheelbase/2), r.surface(s+r.wheelbase/2)
        if (abs(p.z - r.base_z - (rear_z + front_z)/2) > 0.060
                or abs(p.pitch - math.atan2(front_z - rear_z, r.wheelbase)) > 0.085):
            return self.stop("grade_mismatch")
        if vx < -0.055 or vx > r.speed + 0.09 or abs(vy) > 0.14 or abs(wz) > 0.38:
            return self.stop("slip_or_overspeed")

        # Conservative horizontal projection, including upper body, pose error,
        # rotation and lateral coast until the low-level brakes hold.
        longitudinal = r.length/2 + r.height*abs(math.sin(p.pitch))
        lateral = r.breadth/2 + r.height*abs(math.sin(p.roll))
        heading = abs(p.yaw) + abs(wz)*r.reaction_s
        half_y = lateral + longitudinal*math.sin(heading)
        half_x = longitudinal + lateral*math.sin(heading)
        swept_y = abs(p.y) + r.stopping(abs(vy))
        # Only on the flat staging pad, bound both endpoints of the
        # signed braking sweep. Turning toward zero can overshoot it.
        if (self.phase in ("WAIT", "ALIGN") and
                s + half_x + r.uncertainty + r.stopping(abs(vx)) < 0):
            swept_y = max(abs(p.y), abs(p.y + math.copysign(r.stopping(abs(vy)), vy)))
            angle = max(abs(p.yaw), abs(p.yaw + wz*r.reaction_s))
            # Include the interior maximum for short, wide vehicles.
            angle = min(angle, math.atan2(longitudinal, lateral))
            half_y = lateral*math.cos(angle) + longitudinal*math.sin(angle)
        self.margin = float(r.width/2 - swept_y - half_y - r.uncertainty)
        if self.margin < 0.10:
            return self.stop("side_clearance")
        # Refuse a speed/tilt combination that would outrun observed support.
        brake = r.stopping(max(0., vx, self.speed))
        if half_x + brake + r.uncertainty > .84:
            return self.stop("braking_horizon")
        reserve = r.uncertainty + 0.045
        if (s + half_x + brake + reserve >= r.run + 1.
                or s - half_x - r.stopping(max(0., -vx)) - reserve <= -1.):
            return self.stop("end_clearance")
        risk = self.terrain.check(now, s, r.length/2)
        if risk:
            return self.unavailable(risk)
        self.reason = ""

        if self.phase == "WAIT":
            if max(abs(vx), abs(vy), abs(wz)) > 0.04:
                self.stable = None
                return ZERO
            if self.stable is None:
                self.stable = now
            if now - self.stable < 0.38:
                return ZERO
            self.phase, self.since, self.stable = "ALIGN", now, None
        if now - self.since > 45:
            return self.stop("timeout")
        if self.phase == "ALIGN":
            if s > -0.42 or now - self.since > 5.:
                return self.stop("alignment_failed")
            if abs(p.y) < 0.012 and abs(p.yaw) < 0.021 and abs(vy) < 0.03 and abs(wz) < 0.04:
                if self.stable is None:
                    self.stable = now
                elif now - self.stable >= 0.2:
                    self.phase, self.stable = "TRACK", None
            else:
                self.stable = None
        if self.phase == "TRACK":
            if abs(p.y) > 0.060 or abs(p.yaw) > 0.085:
                return self.stop("off_centre")
            if s >= self.progress + 0.035:
                self.progress, self.progress_at = s, now
            if now - self.progress_at > 1.4:
                return self.stop("stalled")
            distance = r.run + 0.50 - s
            if distance <= 0.020:
                if (s - half_x < r.run + reserve or abs(p.pitch) > 0.045 or
                        abs(p.y) > 0.028 or abs(p.yaw) > 0.040):
                    return self.stop("landing_unconfirmed")
                self.phase, self.stable, self.speed = "SETTLE", None, 0.
            else:
                # Begin slowing before the crest regardless of the pitch estimate.
                approach = max(0., r.run - s - .40)
                cap = min(r.speed, math.sqrt(.19**2 + 2*.36*approach))
                if s < .40:
                    cap = min(cap, .19)
                if abs(p.y) > 0.025 or abs(p.yaw) > 0.045:
                    cap = min(0.12, cap)
                self.speed = min(cap, max(0.055, distance*1.55), self.speed + 0.38*dt)
        if self.phase == "SETTLE":
            if (abs(s - r.run - 0.50) > 0.045 or abs(p.y) > 0.03 or abs(p.pitch) > 0.045
                    or abs(p.yaw) > 0.045 or s-half_x < r.run + reserve):
                return self.stop("landing_drift")
            if max(abs(vx), abs(vy), abs(wz)) >= 0.025:
                self.stable = None
            elif self.stable is None:
                self.stable = now
            elif now - self.stable >= 0.40:
                self.phase = "DONE"
            return ZERO

        # Four steerable modules allow independent lateral and heading corrections.
        # Rotate the requested track-frame velocity back to the chassis.
        correction = max(-0.055, min(0.055, -1.6*p.y))
        if self.phase == "ALIGN" and abs(p.yaw) > .013:
            return Drive(flag=Flag.TURN_RIGHT if p.yaw > 0 else Flag.TURN_LEFT)
        flag = Flag.DRIVE if self.phase == "ALIGN" else (Flag.RAMP_DOWN if r.down else Flag.RAMP_UP)
        c, sn = math.cos(p.yaw), math.sin(p.yaw)
        return Drive(self.speed*c + correction*sn, -self.speed*sn + correction*c, flag)
