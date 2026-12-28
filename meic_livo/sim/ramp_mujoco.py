#!/usr/bin/env python3
"""Headless closed loop. Use MuJoCo contacts and ray returns, never feed a survey as a scan."""
from argparse import ArgumentParser
from collections import deque
from dataclasses import dataclass, asdict
from concurrent.futures import ProcessPoolExecutor
import json
import math
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros/meic_livo"))
from meic_livo.ramp import Ramp, ZERO, load_route
from meic_livo.calibration import wrap
from meic_livo.protocol import CommandDecoder, Flag

CONFIG = ROOT / "ros/meic_livo/config/ramp.example.yaml"
RADIUS = 0.065
MODULES = [(x, y) for x in (.21, -.21) for y in (.185, -.185)]
RUN, RISE = 3.5, 0.6
ANGLE = math.atan2(RISE, RUN)
DT = .0025


@dataclass(frozen=True)
class Case:
    name: str
    down: bool = False
    offset: float = 0.
    heading: float = 0.
    friction: float = .82
    mass: float = 36.
    delay: int = 2   # 20 ms command frames
    fault: str = ""
    expect: str = "DONE"
    wind: float = 0.
    bias: float = 0.


def scene(case):
    # 1 m unguarded pad beyond each break. Beyond that there is no collision surface.
    def box(name, pos, size, angle=0.):
        xyz = ' '.join(map(str, pos))
        dims = ' '.join(map(str, size))
        return (f'<geom name="{name}" type="box" pos="{xyz}" size="{dims}" '
                f'euler="0 {-angle} 0" group="0" friction="{case.friction} 0.001 0.0001"/>')

    terrain = box('start', (-.5, 0, -.03), (.5, .5, .03))
    terrain += box('landing', (RUN+.5, 0, RISE-.03), (.5, .5, .03))
    parts = [(0., RUN, -.5, .5)]
    if case.fault == 'missing_edge':
        parts = [(0., 1.65, -.5, .5), (1.65, 2.1, -.5, .12), (2.1, RUN, -.5, .5)]
    for i, (a, b, l, h) in enumerate(parts):
        centre = (a+b)/2
        terrain += box(f'ramp{i}', (centre+.03*math.sin(ANGLE), (l+h)/2,
                                     centre*RISE/RUN-.03*math.cos(ANGLE)),
                       ((b-a)/2/math.cos(ANGLE), (h-l)/2, .03), ANGLE)
    if case.fault == 'obstacle':
        terrain += box('block', (1.8, -.06, .41), (.10, .12, .105), ANGLE)
    modules, actuators = "", ""
    for i, (x, y) in enumerate(MODULES):
        # Spherical tread approximation; each wheel has one spin and one steering axis.
        modules += f"""
        <body pos="{x} {y} {RADIUS-.12}">
          <joint name="steer{i}" axis="0 0 1" armature=".012" damping=".2"/>
          <inertial pos="0 0 0" mass=".5" diaginertia=".002 .002 .002"/>
          <body>
            <joint name="wheel{i}" axis="0 1 0" armature=".003"/>
            <geom type="sphere" size="{RADIUS}" mass="1" group="1" contype="2" conaffinity="1"
                  friction="{case.friction} .001 .0001"/>
          </body>
        </body>"""
        actuators += f"""
        <position joint="steer{i}" kp="48" kv="1.9" forcerange="-6 6"/>
        <velocity joint="wheel{i}" kv="12" forcerange="-7 7"/>"""
    return f"""<mujoco>
      <compiler angle="radian"/>
      <option gravity="0 0 -9.81" timestep="{DT}" integrator="implicitfast"
              cone="elliptic" iterations="40" noslip_iterations="4"/>
      <default><geom solref=".008 1" solimp=".95 .99 .001" condim="3"/></default>
      <worldbody>{terrain}
        <body name="base">
          <freejoint/>
          <geom group="1" contype="2" conaffinity="1" type="box" size=".298 .25 .036" pos="0 0 .015" mass="{case.mass-6}"/>
          {modules}
        </body>
      </worldbody>
      <actuator>{actuators}</actuator>
    </mujoco>"""


def drive(data, command, hold):
    """Velocity servos with nearest steering equivalent and finite steering torque."""
    vx, vy, flag = command
    w = {Flag.TURN_LEFT: .085, Flag.TURN_RIGHT: -.085}.get(flag, 0.)
    for i, (x, y) in enumerate(MODULES):
        u, v = vx - w*y, vy + w*x
        actual = data.qpos[7+2*i]
        if math.hypot(u, v) > .003:
            error = wrap(math.atan2(v, u) - actual)
            if abs(error) > math.pi/2:
                error -= math.copysign(math.pi, error)
            data.ctrl[2*i] = actual + error
        if hold is not None:
            # Model the REQUIRED MCU parking brake as a bounded position hold.
            data.ctrl[2*i+1] = 18.*(hold[i] - data.qpos[8+2*i])
        else:
            data.ctrl[2*i+1] = (u*math.cos(actual) + v*math.sin(actual)) / RADIUS


class Scanner:
    def __init__(self, rng, upright, origin=(.255, 0., .13), body_id=1,
                 elevation=None, azimuth=None, density=None):
        self.rng = rng
        self.origin = tuple(float(v) for v in origin)  # raster origin in base frame (m)
        self.body_id = int(body_id)
        # Generic coverage, not a vendor scan pattern. Ramp uses a downward fan;
        # stairs need positive elevation to see the upper treads/landing (+18 deg).
        elo, ehi = elevation if elevation is not None else (-7 if upright else -51, 4)
        alo, ahi = azimuth if azimuth is not None else (-68, 68)
        naz, nel = density if density is not None else (94, 38)
        az, el = np.meshgrid(np.linspace(alo, ahi, naz), np.linspace(elo, ehi, nel))
        a, e = np.deg2rad(az.ravel()), np.deg2rad(el.ravel())
        # Interleave repeatable angular offsets instead of a permanently aligned ray grid.
        self.sweeps = []
        for i in range(7):
            az = a + math.radians((i*3%7-3)/5.)
            el = e + math.radians((i-3)/5.)
            self.sweeps.append(np.column_stack((np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el))))
        self.index = 0
        self.distance = np.empty(a.size)
        self.ids = np.empty(a.size, dtype=np.int32)
        self.groups = np.array([1, 1, 0, 1, 0, 0], dtype=np.uint8)

    def scan(self, model, data, case, *, body_points=False):
        rot = data.xmat[self.body_id].reshape(3, 3)
        origin = data.xpos[self.body_id] + rot @ np.array(self.origin)
        rays = (self.sweeps[self.index] @ rot.T).copy(order="C")
        self.index = (self.index + 1) % len(self.sweeps)
        mj.mj_multiRay(model, data, origin, rays.ravel(), self.groups, 1, -1, self.ids,
                       self.distance, None, len(rays), 3.)
        # Group 1 also contains other vehicles and props. Mask only our
        # own kinematic tree after raycasting, preserving self-occlusion.
        ids = np.maximum(self.ids, 0)
        own = model.body_rootid[model.geom_bodyid[ids]] == model.body_rootid[self.body_id]
        valid = ((self.ids >= 0) & (self.distance > .1) & ~own
                 & (self.rng.random(len(rays)) > .14))
        distance = self.distance[valid] + self.rng.normal(0., .004, valid.sum())
        if body_points:
            points = self.sweeps[(self.index - 1) % len(self.sweeps)][valid] * distance[:, None]
            points += np.asarray(self.origin)
            points[:, 1] += case.bias
            return points
        points = origin + rays[valid]*distance[:, None]
        points[:, 1] += case.bias
        return points


def run(case, seed=7, trace=None, verbose=False):
    r = load_route(CONFIG, "down" if case.down else "up", training=True)
    ctrl = Ramp(r)
    rng = np.random.default_rng(seed)
    model = mj.MjModel.from_xml_string(scene(case))
    d = mj.MjData(model)
    direction = -1 if case.down else 1
    yaw = r.heading + case.heading
    d.qpos[:7] = [r.origin[0] - direction*.51, case.offset*direction, r.origin[2]+.121,
                  math.cos(yaw/2), 0., 0., math.sin(yaw/2)]
    mj.mj_step(model, d, nstep=100)
    scanner = Scanner(rng, case.fault == "upright")
    pending = deque([ZERO]*case.delay)
    decoder = CommandDecoder()
    command = ZERO
    peak, edge, end, stop_s, terminal, start_s = 0., 1., 1., None, None, None
    triggered = False
    travelled = False
    last_pose = None
    max_pitch, max_speed = 0., 0.
    last_phase = ""
    scan_queue, pose_queue = deque(), deque()
    applied = ZERO
    hold = None
    slope_edge = 1.
    drift = 0.
    stop_y = None
    last_second = deque(maxlen=int(1/DT))
    for k in range(round(48/DT)):
        t = k*DT
        now = 1.+t
        xyz, rot = d.xpos[1], d.xmat[1].reshape(3, 3)
        s, y = direction*(xyz[0]-r.origin[0]), direction*xyz[1]
        # Physical metrics are sampled at the physics timestep, independent of input errors.
        half_x = abs(rot[0,0])*.31 + abs(rot[0,1])*.27 + abs(rot[0,2])*.24
        half_y = abs(rot[1,0])*.31 + abs(rot[1,1])*.27 + abs(rot[1,2])*.24
        if s + half_x >= 0 and s - half_x <= RUN:
            peak = max(peak, abs(y))
            travelled = True
            slope_edge = min(slope_edge, .50 - abs(y) - half_y)
        if stop_s is not None:
            drift = max(drift, math.hypot(s-stop_s, y-stop_y))
            last_second.append((s, y))
        edge = min(edge, .50 - abs(y) - half_y)
        end = min(end, 1.+s-half_x, RUN+1.-s-half_x)
        max_pitch = max(max_pitch, abs(math.asin(rot[2, 0])))
        max_speed = max(max_speed, abs(d.qvel[0]))
        if s >= 1.45 and not triggered:
            triggered = True
            start_s = s
            trigger_t = t
        active = triggered and t-trigger_t < .7
        if k % 20 == 0 and not (active and case.fault == "cloud_loss"):
            scan_queue.append((k+12, now, scanner.scan(model, d, case)))
        if scan_queue and scan_queue[0][0] <= k:
            _, ts, points = scan_queue.popleft()
            ctrl.terrain.observe(ts, points)
        if k % 8 == 0:
            if not (active and case.fault == "tf_loss"):
                estimate = xyz + rng.normal(0., .00045, 3)
                estimate[1] += case.bias
                if active and case.fault == "tf_jump":
                    estimate[1] += .12
                pose_queue.append((k+8, r.pose(now, estimate, rot)))
            if pose_queue and pose_queue[0][0] <= k:
                _, last_pose = pose_queue.popleft()
            if active and case.fault == "roll":
                from dataclasses import replace
                last_pose = replace(last_pose, roll=.115)
            command = ctrl.tick(now, last_pose, not (active and case.fault == "estop"))
            pending.append(decoder.feed(command.wire(k//8))[0].drive)
            applied = pending.popleft()
            if verbose and (ctrl.phase != last_phase or k % 400 == 0):
                print('%5.2f %s %s s=%.3f y=%.4f yaw=%.3f pitch=%.3f v=%.3f cmd=%.3f holes=%d' %
                      (t, ctrl.phase, ctrl.reason, s, y, last_pose.yaw if last_pose else 0.,
                       math.asin(rot[2,0]), d.qvel[0], command[0], ctrl.terrain.missing))
                last_phase = ctrl.phase
            if trace is not None:
                trace.append([round(float(v), 6) for v in
                              (t, s, y, xyz[2], half_x, half_y, direction*d.qvel[0], *command)]
                             + [ctrl.phase, ctrl.reason, d.qpos.tolist()])
            if ctrl.phase in ("FAULT", "DONE"):
                if terminal is None:
                    terminal, stop_s, stop_y = t, s, y
                if command != ZERO:
                    raise AssertionError("Command after termination")
                if t-terminal >= 3.0:
                    break
            if ctrl.phase == "WAIT" and t > 4.:
                break
        d.xfrc_applied[1, 1] = case.wind if triggered and t - trigger_t < .18 else 0.
        if applied != ZERO:
            hold = None
        elif hold is None:
            hold = d.qpos[8::2].copy()
        drive(d, applied, hold)
        mj.mj_step(model, d)
        if edge < 0 or end < 0 or xyz[2] < -.05:
            break
    outcome = ctrl.reason or ctrl.phase
    creep = math.dist(last_second[-1], last_second[0]) if last_second else 0.
    ok = (creep < .003 and outcome == case.expect and edge >= .10 and end >= .045 and max_pitch < .25
          and abs(d.qvel[0]) < .018 and abs(d.qvel[1]) < .018)
    if case.expect == 'DONE':
        ok = ok and travelled and peak <= .04 and abs(s - RUN - .50) <= .045 and abs(y) <= .03
    elif case.fault == 'upright':
        ok = ok and not travelled and abs(s+.51) < .01
    else:
        ok = ok and ctrl.phase == "FAULT" and drift <= .18
        if case.fault in ("missing_edge", "obstacle"):
            ok = ok and s + half_x < 1.60
        if start_s is not None:
            ok = ok and abs(s - start_s) < .25
    return dict(case=case.name, passed=bool(ok), result=outcome, direction="down" if case.down else "up",
                elapsed_s=round(terminal if terminal is not None else t, 2), final_s=round(float(s), 4),
                peak_y_mm=round(float(peak)*1000, 1) if travelled else None,
                edge_mm=round(float(edge)*1000, 1),
                slope_edge_mm=round(float(slope_edge)*1000, 1) if travelled else None,
                creep_mm=round(creep*1000, 2), end_mm=round(float(end)*1000, 1),
                peak_pitch_deg=round(math.degrees(max_pitch), 2), peak_speed_mps=round(float(max_speed), 3),
                drift_mm=round(drift*1000, 1) if terminal is not None else None)


CASES = [Case('up'), Case('down', True),
         Case('align_up', offset=.042, heading=-.060),
         Case('align_down', True, offset=-.040, heading=.055),
         Case('loaded', offset=-.027, heading=.038, mass=51, delay=5, friction=.48, bias=.018),
         Case('disturbance', True, offset=.012, heading=.025, delay=4, friction=.45,
              wind=-160., bias=.014),
         Case('slide', True, friction=.45, wind=215., delay=4, expect="slip_or_overspeed"),
         Case('gap', fault='missing_edge', expect="unknown_support"),
         Case('box', True, fault='obstacle', expect="step_drop_obstacle"),
         Case('cloud', True, fault='cloud_loss', expect="cloud_timeout"),
         Case('tf', fault='tf_loss', expect="pose_timeout"),
         Case('roll', True, fault='roll', expect='attitude'),
         Case('jump', fault='tf_jump', expect="pose_jump"),
         Case('estop', True, fault='estop', expect="not_ready"),
         Case('blind', fault='upright', expect="unknown_support")]


def randomized(n):
    rng = np.random.default_rng(1126)
    for i in range(n):
        yield Case(f"sample_{i:03}", bool(i % 2), offset=rng.uniform(-.035, .035),
                   heading=rng.uniform(-.055, .055), friction=rng.uniform(.40, .95),
                   mass=rng.uniform(30., 52.), delay=int(rng.integers(1, 6)),
                   wind=rng.uniform(-85., 85.), bias=rng.uniform(-.020, .020))


def evaluate(job):
    case, seed, output = job
    trace = [] if output and not case.name.startswith("sample_") else None
    report = run(case, seed=seed, trace=trace)
    if trace:
        (output / (case.name + ".json")).write_text(json.dumps(trace))
    return report


def main():
    p = ArgumentParser()
    p.add_argument("--case", choices=[c.name for c in CASES])
    p.add_argument("--output", type=Path)
    p.add_argument("--trials", type=int, default=0)
    p.add_argument("--jobs", type=int, default=1)
    args = p.parse_args()
    if args.trials < 0 or not 1 <= args.jobs <= 32 or (args.case and args.trials):
        p.error("Choose --case or nonnegative --trials, and 1..32 jobs")
    if args.output:
        args.output.mkdir(exist_ok=True, parents=True)
    cases = [case for case in CASES if not args.case or case.name == args.case]
    cases.extend(randomized(args.trials))
    jobs = [(case, 7 if case in CASES else 1000+i, args.output) for i, case in enumerate(cases)]
    results = []
    with ProcessPoolExecutor(args.jobs) as pool:
        for report in pool.map(evaluate, jobs):
            print(json.dumps(report), flush=True)
            results.append(report)
    if args.output:
        (args.output / "results.json").write_text(json.dumps(results, indent=2)+'\n')
        (args.output / "inputs.json").write_text(json.dumps([
            dict(seed=seed, **asdict(case)) for case, seed, _ in jobs], indent=2)+'\n')
    passing = sum(item["passed"] for item in results)
    print(f"{passing}/{len(results)} matched expectations")
    return int(passing != len(results))


if __name__ == "__main__":
    sys.exit(main())
