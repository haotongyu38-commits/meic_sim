"""Reproducible policy integration tests. Nav2 staging is emulated, not a map planner."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys
import tempfile

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros/meic_livo"))
from meic_livo.protocol import (BRAKE_OK, LIFT_UP_OK, LIFT_DOWN_OK, READY, CLIMBS, STATUS, Link,
                                CommandDecoder, Decoder, Drive, Flag, IDLE, RUNNING, SUCCEEDED, encode)
from meic_livo.ramp import Ramp, Pose
from meic_livo.routes import Journey, load_plan
from meic_livo.stairs import Feedback

CONFIG = ROOT/"ros/meic_livo/config/routes.example.yaml"
FULL = ["entry_up", "upper_up", "upper_down", "entry_down"]
BITS = READY | BRAKE_OK | LIFT_UP_OK | LIFT_DOWN_OK


def plan(policy, legs=FULL):
    cfg = yaml.safe_load(CONFIG.read_text())
    cfg.update(profile="training", policy=policy, itinerary=legs)
    for key in ("ramp_file", "stairs_file"):
        cfg[key] = str(CONFIG.parent/cfg[key])
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)/"plan.yaml"
        path.write_text(yaml.safe_dump(cfg))
        return load_plan(path)


def samples(controller, block):
    r, t = controller.r, controller.terrain
    if isinstance(controller, Ramp):
        s, y = np.meshgrid(t.centres, (np.arange(8)-3.5)*r.limit/4)
    else:
        s, y = np.meshgrid(t.rows+.15, np.linspace(-.32,.32,5))
    s, y = s.ravel(), y.ravel()
    z = r.surface(s)
    if block:
        z[0] += .14
    xy = np.column_stack([s,y]) @ r.axes + r.origin[:2]
    return np.column_stack([xy,z])


def position(c, s, now):
    r = c.r
    if isinstance(c, Ramp):
        rear, front = r.surface(s-r.wheelbase/2), r.surface(s+r.wheelbase/2)
        z, pitch = (rear+front)/2, math.atan2(front-rear, r.wheelbase)
    else:
        z, pitch = r.origin[2], 0.
        dz = np.diff(np.r_[0., r.levels])
        for height, edge in zip(dz, r.edges):
            z += height*min(1.,max(0.,(s-edge+.15)/.30))
    return Pose(now, s, 0., float(z+r.base_z), 0., pitch, 0.)


def run(policy, expected, fault="", legs=FULL):
    mission = Journey(plan(policy, legs))
    tx, peer, parser = Link(.15), CommandDecoder(), Decoder()
    packet = peer.feed(tx.issue(Drive(), .98))[0]
    bits = BITS if fault != "no_lift" else READY | BRAKE_OK
    current = cloud = fb = None
    completed = []
    seen = set()
    s = 0.
    for k in range(10000):
        now = 1.+k*.02
        if mission.phase == "GOAL":
            token = mission.sent()
            mission.accepted(token, not (fault == "reject" and token == 1), now)
        if current is not mission.controller:
            current = mission.controller
            # Nav2 mock teleports only between flat approach goals.
            s = -current.r.staging
            cloud = samples(current, fault in ("blocked", "fixed_blocked") and mission.token == 1)
        if mission.phase == "NAV" and now-mission.since > .20:
            mission.arrived(mission.token, "success", now)
            current = mission.controller
        if k % 5 in (0, 3):
            if not (fault == "lost_cloud" and mission.phase == "SEGMENT" and s > -.20):
                current.terrain.observe(now, cloud)
            status = IDLE
            if packet.drive.flag in CLIMBS:
                seen.add(packet.task)
                status = SUCCEEDED if s >= current.r.finish-.013 else RUNNING
            data = encode(STATUS, k, bits, status, packet.task, 150, packet.drive.flag if packet.task else 0,
                          packet.seq, 0)
            _, seq, values = parser.feed(data)[0]
            reply = tx.accept(seq, values, now)
            if reply:
                fb = Feedback(now, reply.status, reply.echo)
        old_phase = mission.phase
        drive = mission.tick(now, position(current, s, now), fb, bits)
        if old_phase != "HOLD" and mission.phase == "HOLD":
            completed.append(mission.option.name)
        packet = peer.feed(tx.issue(drive, now))[0]
        if mission.phase in ("DONE", "FAULT"):
            break
        s += packet.drive.vx*.02
    expected_state = {"lost_cloud": "cloud_timeout", "fixed_blocked": ("unexpected_surface" if policy == "stairs_up_ramp_down"
                                                                         else "step_drop_obstacle")}.get(fault, "DONE")
    result = mission.reason or mission.phase
    ok = (result == expected_state and completed == expected and drive == Drive()
          and len(seen) == sum(name != "ramp" for name in expected))
    return dict(policy=policy, scenario=fault or "round_trip", passed=ok, result=result,
                selected=" / ".join(completed), goal_count=mission.token, lift_tasks=len(seen))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", type=Path)
    args = parser.parse_args()
    results = []
    for policy, up, down in [("ramp_first","ramp","ramp"), ("stairs_first","stairs","stairs"),
                             ("ramp_up_stairs_down","ramp","stairs"), ("stairs_up_ramp_down","stairs","ramp")]:
        results.append(run(policy, [up,"upper","upper",down]))
    for policy, alternative in [("ramp_first", "stairs"), ("stairs_first", "ramp")]:
        for fault in ["blocked", "reject"]:
            results.append(run(policy, [alternative], fault, ["entry_up"]))
    for policy in ("stairs_up_ramp_down", "ramp_up_stairs_down"):
        results.append(run(policy, [], "fixed_blocked", ["entry_up"]))
    results.append(run("stairs_first", ["ramp"], "no_lift", ["entry_up"]))
    results.append(run("ramp_first", [], "lost_cloud", ["entry_up"]))
    if args.csv:
        with args.csv.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(results[0]), lineterminator="\n")
            w.writeheader()
            w.writerows(results)
    for row in results:
        print(json.dumps(row))
    n = sum(r["passed"] for r in results)
    print(f"{n}/{len(results)} matched expectations")
    return int(n != len(results))


if __name__ == "__main__":
    sys.exit(main())
