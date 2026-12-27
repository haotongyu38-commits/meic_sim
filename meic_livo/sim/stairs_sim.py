"""MuJoCo scene ray tests with a kinematic MCU, not a model of the lift mechanism."""
import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros/meic_livo"))
from meic_livo.protocol import (CommandDecoder, Decoder, Drive, Flag, Link, READY, STATUS, encode,
                                BRAKE_OK, LIFT_UP_OK, LIFT_DOWN_OK, CLIMBS, REQUEST, EXECUTE,
                                IDLE, RUNNING, SUCCEEDED, FAILED)
from meic_livo.stairs import Feedback, Stairs, load_steps

CONFIG = ROOT / "ros/meic_livo/config/stairs.example.yaml"


@dataclass(frozen=True)
class Case:
    name: str
    section: str
    offset: float = .036
    heading: float = -.044
    fault: str = ""
    expect: str = "DONE"
    down: bool = False


CASES = [
    Case("entry", "entry"), Case("upper", "upper", -.032, .051),
    Case("entry_right", "entry", -.046, .034), Case("upper_left", "upper", .042, -.057),
    Case("entry_down", "entry", .016, -.032, down=True),
    Case("upper_down", "upper", -.035, .041, down=True),
    Case("entry_down_right", "entry", -.028, .023, down=True),
    Case("upper_down_left", "upper", .033, -.047, down=True),
    Case("entry_down_cloud", "entry", fault="cloud", expect="cloud_timeout", down=True),
    Case("upper_down_stall", "upper", fault="stall", expect="stalled", down=True),
    Case("no_ack", "entry", fault="no_ack", expect="ack_timeout"),
    Case("wrong_echo", "upper", fault="wrong_echo", expect="bad_reply"),
    Case("old_id", "entry", fault="old_id", expect="bad_reply"),
    Case("early_finish", "entry", fault="early_finish", expect="landing_unconfirmed"),
    Case("fault", "upper", fault="fault", expect="mechanism_failure"),
    Case("stall", "entry", fault="stall", expect="stalled"),
    Case("missed_last_lift", "entry", fault="short", expect="height_mismatch"),
    Case("cloud", "upper", fault="cloud", expect="cloud_timeout"),
    Case("pose", "entry", fault="pose", expect="pose_timeout"),
    Case("lost_status", "upper", fault="lost_status", expect="no_permission"),
    Case("wrong_height", "upper", fault="wrong_height", expect="unexpected_surface"),
    Case("missing", "entry", fault="missing", expect="unexpected_surface"),
    Case("blind_lane", "entry", fault="blind", expect="missing_tread_or_landing"),
    Case("low_upright_sensor", "entry", fault="upright", expect="missing_tread_or_landing"),
    Case("slip", "upper", fault="slip", expect="off_centre"),
    Case("obstacle", "entry", fault="obstacle", expect="unexpected_surface"),
    Case("stale_success", "upper", fault="stale_success", expect="bad_reply"),
]


class RayScene:
    """Dimensions are specified independently of the survey YAML."""
    def __init__(self, case):
        def box(x1, x2, y1, y2, z):
            if case.down:
                far = .9 if case.section == "entry" else 0.
                x1, x2 = far-x2, far-x1
                z -= .6 if case.section == "entry" else .3
            return (f'<geom type="box" pos="{(x1+x2)/2} {(y1+y2)/2} {(z-1.)/2}" '
                    f'size="{(x2-x1)/2} {(y2-y1)/2} {(z+1.)/2}"/>')
        parts = box(-2.1, 0, -.50, .50, 0.)
        if case.section == "entry":
            for i in range(3):
                upper_y = .12 if i == 1 and case.fault == "missing" else .50
                parts += box(i*.30, (i+1)*.30, -.50, upper_y, (i+1)*.15)
            parts += box(.9, 1.9, -.50, .50, .60)
        else:
            parts += box(0., 3., -1.5, 1.5, .24 if case.fault == "wrong_height" else .30)
        if case.fault == "obstacle":
            parts += box(.34, .55, -.16, .16, .51)
        self.m = mj.MjModel.from_xml_string("<mujoco><worldbody>"+parts+"</worldbody></mujoco>")
        self.d = mj.MjData(self.m)
        mj.mj_forward(self.m, self.d)
        self.fault = case.fault
        self.upright = case.fault == "upright"
        self.sweeps = []
        for i in range(6):
            a, e = np.meshgrid(np.linspace(-math.pi, math.pi, 128, endpoint=False)+.007*i,
                               np.deg2rad(np.linspace(-7. if self.upright else -51.,
                                                      51. if self.upright else 6., 74)+.130*i))
            a, e = a.ravel(), e.ravel()
            self.sweeps.append(np.column_stack((np.cos(e)*np.cos(a), np.cos(e)*np.sin(a), np.sin(e))))
        self.rng = np.random.default_rng(39)

    def cast(self, origin, rays):
        # Slab intersections for axis-aligned boxes, cross-checked against mj_ray.
        inv = 1. / np.where(np.abs(rays) < 1e-12, 1e-12, rays)
        dist = np.full(len(rays), np.inf)
        for centre, half in zip(self.d.geom_xpos, self.m.geom_size):
            a, b = ((centre-half-origin)*inv).T, ((centre+half-origin)*inv).T
            near = np.maximum(np.maximum(np.minimum(a[0], b[0]), np.minimum(a[1], b[1])), np.minimum(a[2], b[2]))
            far = np.minimum(np.minimum(np.maximum(a[0], b[0]), np.maximum(a[1], b[1])), np.maximum(a[2], b[2]))
            dist = np.minimum(dist, np.where((near > 0.) & (far >= near), near, np.inf))
        return dist

    def scan(self, i, route, s, y, lift, yaw):
        origin = np.array([s-.16*math.cos(yaw), y-.16*math.sin(yaw), lift+(.40 if self.upright else .82)])
        rays = self.sweeps[i % len(self.sweeps)]
        dist = self.cast(origin, rays)
        ok = (dist > .1) & (dist < 4.) & (self.rng.random(len(rays)) > .09)
        xyz = origin + rays[ok]*(dist[ok]+self.rng.normal(0., .002, ok.sum()))[:, None]
        if self.fault == "blind":
            xyz = xyz[~((xyz[:, 0] > .30) & (xyz[:, 0] < .60) & (xyz[:, 1] > .20))]
        xyz[:, :2] = xyz[:, :2] @ route.axes
        return xyz + route.origin


def lift_height(section, s, fault):
    if section == "entry":
        count = 3 if fault == "short" else 4
        return sum(.15*min(1., max(0., (s+.18-.30*i)/.30)) for i in range(count))
    return .30*min(1., max(0., (s+.27)/.50))


def run(case, trace=None):
    r = load_steps(CONFIG, case.section, down=case.down, training=True)
    c = Stairs(r)
    scanner = RayScene(case)
    decoder, reply, link = CommandDecoder(), Decoder(), Link(.15)
    delay = deque([None]*3)
    triggers = action_id = 0
    sign = -1 if case.down else 1
    x, y, yaw, lift = -r.staging, case.offset, case.heading, 0.
    last, ack, cmd, packet = None, None, Drive(), None
    stop_at, terminal = None, None
    pauses = set()
    pause_until = peak = 0.
    edge = 1.
    for k in range(2601):
        now = 1. + k*.02
        faulted = action_id and x > -.22
        if k % 5 in (0, 3):
            if not (faulted and case.fault == "cloud"):
                c.terrain.observe(now, scanner.scan((2*k)//5, r, x, y, lift, yaw))
            status, echo, task = IDLE, 0, 0
            if action_id and case.fault != "no_ack":
                status, echo, task = RUNNING, r.flag, action_id
                if case.fault == "wrong_echo":
                    echo = Flag.STAIRS
                if case.fault == "old_id":
                    task ^= 1
                if case.fault == "stale_success" or (faulted and case.fault == "early_finish"):
                    status = SUCCEEDED
                if faulted and case.fault == "fault":
                    status = FAILED
                if x >= r.finish-.013:
                    status = SUCCEEDED
            if packet and not (faulted and case.fault == "lost_status"):
                raw = encode(STATUS, k, READY | BRAKE_OK | LIFT_UP_OK | LIFT_DOWN_OK,
                             status, task, 150, echo, packet.seq, 0)
                _, seq, values = reply.feed(raw)[0]
                try:
                    report = link.accept(seq, values, now)
                    if report:
                        ack = Feedback(now, report.status, report.echo)
                except ValueError:
                    c.stop("bad_reply")
        if not (faulted and case.fault == "pose"):
            psi = r.heading+yaw
            rot = np.array([[math.cos(psi), -math.sin(psi), 0.],
                            [math.sin(psi), math.cos(psi), 0.], [0., 0., 1.]])
            pos = r.origin.copy()
            pos[:2] += np.array([x, y]) @ r.axes
            pos[2] += lift + r.base_z
            last = r.pose(now, pos, rot)
        cmd = c.tick(now, last, ack)
        if c.phase in ("DONE", "FAULT"):
            assert cmd == Drive()
            if terminal is None:
                terminal, stop_at = now, x
            if now-terminal >= 1.:
                break
        if c.phase == "WAIT" and now > 4.:
            break
        delay.append(decoder.feed(link.issue(cmd, now))[0])
        packet = delay.popleft()
        received = packet.drive if packet else Drive()
        if received.flag in CLIMBS:
            if not action_id:
                assert received.flag == r.flag and received.vx == received.vy == 0.
                assert packet.bits & REQUEST and abs(x+r.trigger) < .03
                triggers += 1
                action_id = packet.task
            assert action_id == packet.task
            peak = max(peak, abs(y))
        elif action_id:
            assert received.flag == Flag.STOP
            action_id = 0
        if action_id:
            for i, e in enumerate(r.edges):
                if x > e-.24 and i not in pauses:
                    pauses.add(i)
                    pause_until = now+.35
        allowed = not action_id or (case.fault != "stall" and now >= pause_until and packet.bits & EXECUTE)
        w = {Flag.TURN_LEFT: .085, Flag.TURN_RIGHT: -.085}.get(received.flag, 0.)
        yaw += .02*w
        speed = received.vx if allowed else 0.
        lateral = received.vy if allowed else 0.
        x += .02*(speed*math.cos(yaw)-lateral*math.sin(yaw))
        y += .02*(speed*math.sin(yaw)+lateral*math.cos(yaw))
        if faulted and case.fault == "slip":
            y += .02*.07
        lift = sign*lift_height(case.section, x, case.fault)
        edge = min(edge, .5-abs(y)-.27*abs(math.cos(yaw))-.31*abs(math.sin(yaw)))
        if trace is not None:
            trace.append([round(now-1., 3), x, y, lift, yaw, *cmd, c.phase, c.reason])
    result = c.reason or c.phase
    ok = result == case.expect and triggers <= 1 and edge >= .10 and cmd == Drive()
    if case.expect == "DONE":
        ok &= (triggers == 1 and abs(x-r.finish)<.045 and peak<.03
               and abs(lift - sign*(.60 if case.section == "entry" else .30)) < .01)
    elif case.fault in ("missing", "blind", "wrong_height", "obstacle", "upright"):
        ok &= triggers == 0 and x < -.95
    else:
        ok &= triggers == 1 and c.phase == "FAULT" and abs(x-stop_at) < .04
    return dict(name=case.name, section=case.section, direction="down" if case.down else "up",
                passed=bool(ok), expected=case.expect, result=result, requests=triggers,
                s_m=round(x, 4), rise_m=round(lift, 4), peak_y_mm=round(peak*1000, 1),
                edge_mm=round(edge*1000, 1), elapsed_s=round((terminal or now)-1, 3))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", choices=[c.name for c in CASES])
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    for case in (CASES[0], CASES[1], CASES[4], CASES[5]):
        scene = RayScene(case)
        for x in (-1., -.64, .33):
            org = np.array([x, .01, .82+(-1 if case.down else 1)*lift_height(case.section, x, "")])
            rays = scene.sweeps[1][::19].copy()
            distances = scene.cast(org, rays)
            ids = np.empty(1, np.int32)
            ref = [mj.mj_ray(scene.m, scene.d, org, ray, None, 1, -1, ids) for ray in rays]
            np.testing.assert_allclose(np.where(np.isinf(distances), -1., distances), ref, atol=1e-8)
    results = []
    for case in CASES:
        if args.case and args.case != case.name:
            continue
        trace = []
        report = run(case, trace)
        print(json.dumps(report), flush=True)
        results.append(report)
        if args.output:
            args.output.mkdir(parents=True, exist_ok=True)
            (args.output/(case.name+".json")).write_text(json.dumps(trace))
    if args.output:
        (args.output/"results.json").write_text(json.dumps(results, indent=2)+"\n")
    n = sum(r["passed"] for r in results)
    print(f"{n}/{len(results)} matched expectations")
    return int(n != len(results))


if __name__ == "__main__":
    sys.exit(main())
