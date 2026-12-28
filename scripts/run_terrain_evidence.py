#!/usr/bin/env python3
"""Record 2.5D A*, the local planner path, and physical MuJoCo travel."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from physim.field_consistency import collision_mjc, is_obstacle, ray_height
from physim.integrated_loop import load_route, run_integrated
from physim.terrain_plan import plan_ramp_lane

RAMP = ROOT / "meic_livo/ros/meic_livo/config/ramp.nuwa_v4_field_red.yaml"


def record(direction, seed=7, *, offset=0., yaw_error=0.):
    route = load_route(RAMP, direction, training=True)
    m, d = collision_mjc()

    def height(x, y):
        z, name = ray_height(m, d, x, -y)
        return None if is_obstacle(name) else z

    path, elevation = plan_ramp_lane(route, height)
    frames = []
    cloud = []
    last_scan_stamp = None

    def save(f):
        nonlocal last_scan_stamp, cloud
        p = [f[k] for k in ("x", "y", "z")]
        along, offset = route.axes @ (np.asarray(p[:2]) - route.origin[:2])
        rotation = f["data"].xmat[f["model"].body("base").id].reshape(3, 3)
        ground_yaw = float(np.arctan2(rotation[1, 0], rotation[0, 0]))
        frames.append({"time": f["sim_t"], "phase": f["phase"], "xyz": p, "estimate": f["est"],
                       "s": float(along), "offset": float(offset), "speed": f["speed"],
                       "heading_rad": ground_yaw, "command": f["mcu_output"],
                       "evidence": f["evidence"]})
        if f["scan_cloud"] is not None and f["scan_stamp"] != last_scan_stamp and f["phase"] == "TRACK":
            cloud = np.asarray(f["scan_cloud"]).tolist()
            last_scan_stamp = f["scan_stamp"]

    result = run_integrated(seed=seed, world="competition", route_config=RAMP, direction=direction,
                            competition_visuals=False, record_callback=save, record_every=8,
                            spawn_lateral_m=offset, spawn_yaw_error_rad=yaw_error)
    active = [f for f in frames if 0 <= f["s"] <= route.run]
    center_error = max((abs(f["offset"]) for f in active), default=None)
    yaw_error = max((abs(float(np.arctan2(np.sin(f["heading_rad"]-route.heading),
                                         np.cos(f["heading_rad"]-route.heading)))) for f in active), default=None)
    return {"schema": "meic_sim.terrain_evidence.v1", "frame": route.frame,
            "field": "web_v4", "seed": seed, "direction": direction,
            "spawn_offset_m": offset, "spawn_yaw_error_rad": yaw_error,
            "map_source": "static MuJoCo collision raycast, web_v4", "route_source": str(RAMP.relative_to(ROOT)),
            "path_2p5d": path, "path_local": [p[:3] for p in route.path()],
            "elevation": elevation, "last_track_scan": cloud, "frames": frames,
            "metrics": {"outcome": result["outcome"], "reason": result["reason"],
                        "max_center_error_m": center_error, "max_heading_error_rad": yaw_error,
                        "odometry_final_error_m": result["estimate_error_m"]}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--direction", choices=("up", "down"), required=True)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--spawn-offset-m", type=float, default=0.)
    parser.add_argument("--spawn-yaw-error-rad", type=float, default=0.)
    args = parser.parse_args()
    evidence = record(args.direction, args.seed, offset=args.spawn_offset_m, yaw_error=args.spawn_yaw_error_rad)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(evidence, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(evidence["metrics"], ensure_ascii=False))
    return int(evidence["metrics"]["outcome"] != "DONE")


if __name__ == "__main__":
    sys.exit(main())
