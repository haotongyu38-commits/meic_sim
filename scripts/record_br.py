"""Capture a single V4 ramp trial with the competition props and four robots."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from physim.br_stream import BRStream
from physim.integrated_loop import run_integrated


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--seconds", type=float, default=1.)
    p.add_argument("--direction", choices=("up", "down"), default="up")
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--ros", action="store_true")
    args = p.parse_args()
    if not 0.05 <= args.seconds <= 60:
        p.error("seconds must be in [0.05,60]")
    ros = None
    if args.ros:
        from physim.br_ros import Publisher
        ros = Publisher()
    counts = Counter()
    out = args.output
    out.mkdir(parents=True, exist_ok=False)
    with (out/"frames.jsonl").open("x") as log:
        def sink(kind, ns, payload):
            if ros:
                ros(kind, ns, payload)
            if kind == "clock":
                return
            counts[kind] += 1
            name = f"{kind}_{ns:012d}.npz"
            np.savez_compressed(out/name, **payload)
            print(json.dumps(dict(sensor=kind, stamp_ns=ns, file=name,
                                  received_ns=stream.ns)), file=log)

        stream = BRStream(sink)
        try:
            result = run_integrated(seed=args.seed, world="competition", direction=args.direction,
                                    route_config=ROOT/"meic_livo/ros/meic_livo/config/ramp.nuwa_v4_field_red.yaml",
                                    max_time_s=args.seconds, record_callback=stream, record_every=1)
        finally:
            stream.close()
            if ros:
                ros.close()
    report = dict(seed=args.seed, direction=args.direction, counts=dict(counts),
                  elapsed_ns=stream.ns, outcome=result["outcome"], reason=result["reason"],
                  controller="meic_livo Ramp + wheel/IMU", extrinsics=stream.ext)
    (out/"run.json").write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(counts, result["outcome"], result["reason"])
    return 0 if result["outcome"] == "DONE" else 2


if __name__ == "__main__":
    sys.exit(main())
