"""Audit or replay an immutable BR sensor trial on simulation time."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys
import time
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))


def replay(folder, sink=None, rate=1.):
    report = json.loads((folder/"run.json").read_text())
    counts = Counter()
    previous = 0
    start = time.monotonic()
    periods = {"camera":30, "imu":200, "lidar":20}
    rays = []
    with (folder/"frames.jsonl").open() as file:
        for line in file:
            item = json.loads(line)
            kind, ns, now = item["sensor"], item["stamp_ns"], item["received_ns"]
            counts[kind] += 1
            expected = math.ceil(counts[kind]*400/periods[kind])*2500000
            stamp = expected - (47500000 if kind=="lidar" else 0)
            if now != expected or ns != stamp or now < previous or item["file"] != f"{kind}_{ns:012d}.npz":
                raise ValueError(f"Invalid timing or filename {item}")
            with np.load(folder/item["file"], allow_pickle=False) as files:
                data = dict(files)
            if kind == "lidar":
                xyz, offsets = data["xyz"], data["offset_ns"]
                if (set(data) != {"xyz","offset_ns"} or xyz.shape != (len(offsets),3)
                        or offsets.dtype != np.uint32 or not len(xyz) or offsets.max() > now-ns
                        or np.any(offsets[1:] < offsets[:-1]) or not np.isfinite(xyz).all()):
                    raise ValueError(item)
                rays.append(len(xyz))
            elif kind == "camera":
                rgb, depth = data["rgb"], data["depth_mm"]
                if (set(data) != {"rgb","depth_mm","K"} or rgb.shape != (480,848,3)
                        or depth.shape != rgb.shape[:2] or rgb.dtype != np.uint8
                        or depth.dtype != np.uint16 or data["K"].shape != (4,)
                        or not np.isfinite(data["K"]).all()):
                    raise ValueError(item)
            elif set(data) != {"accel","gyro"} or any(
                    a.shape != (3,) or not np.isfinite(a).all() for a in data.values()):
                raise ValueError(item)
            if sink:
                if now != previous:
                    time.sleep(max(0.,start + now/1e9/rate-time.monotonic()))
                    sink("clock", now, {})
                sink(kind, ns, data)
            previous = now
    if counts != report["counts"] or not rays or any(
            counts[k] != report["elapsed_ns"]*hz//10**9 for k,hz in periods.items()):
        raise ValueError("missing or excess samples")
    return dict(counts=dict(counts), min_points=min(rays), max_points=max(rays),
                outcome=report["outcome"], reason=report["reason"], elapsed_ns=report["elapsed_ns"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--ros", action="store_true")
    parser.add_argument("--rate", type=float, default=1.)
    args = parser.parse_args()
    if not 0 < args.rate <= 10:
        parser.error("invalid rate")
    print(json.dumps(replay(args.folder)))
    if args.ros:
        from physim.br_ros import Publisher
        pub = Publisher()
        try:
            time.sleep(2.)
            replay(args.folder, pub, args.rate)
        finally:
            pub.close()
