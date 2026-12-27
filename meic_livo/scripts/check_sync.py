#!/usr/bin/env python3
"""Measure camera/cloud pairing from the live mapper's /meic/fusion_stats."""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=20.0, help="Measured seconds")
    parser.add_argument("--min-rgb-hz", type=float, default=28.0)
    parser.add_argument("--min-cloud-hz", type=float, default=18.0)
    parser.add_argument("--min-pair-ratio", type=float, default=0.90)
    parser.add_argument("--max-skew-ms", type=float, default=25.0)
    args = parser.parse_args()
    if (args.duration < 5 or not 0 < args.min_pair_ratio <= 1 or
            min(args.min_rgb_hz, args.min_cloud_hz, args.max_skew_ms) <= 0):
        parser.error("Use a measurement of at least 5 s and positive sync limits")

    reports = []
    rclpy.init()
    node = None
    try:
        node = Node("meic_check_sync")
        node.create_subscription(String, "/meic/fusion_stats",
                                 lambda msg: reports.append(json.loads(msg.data)), 5)
        deadline = time.monotonic() + args.duration + 6
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if sum(m["interval_s"] for m in reports[1:]) >= args.duration:
                break
    except KeyboardInterrupt:
        return 130
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

    intervals = reports[1:]
    duration = sum(m["interval_s"] for m in intervals)
    if duration < args.duration:
        print("FAIL: incomplete telemetry from /meic/fusion_stats")
        return 1
    count = {key: sum(m["counts"].get(key, 0) for m in intervals) for key in intervals[0]["counts"]}
    rgb_hz, cloud_hz = count["rgb"] / duration, count["cloud"] / duration
    ratios = count["paired"] / max(count["cloud"], 1)
    skew = max((m["pair_abs_max_ms"] for m in intervals if m["pair_abs_max_ms"] is not None),
               default=float("inf"))
    drop = count["cloud_queue_drop"] + count["pair_queue_drop"]
    print(f"RGB {rgb_hz:.1f} Hz | cloud {cloud_hz:.1f} Hz | pairs {ratios:.1%} | "
          f"max skew {skew:.2f} ms | queue drops {drop}")
    print(f"mapped={count['mapped']} colored={count['colored']} no_rgb={count['no_rgb']} "
          f"cloud_tf={count['cloud_tf']} camera_tf={count['camera_tf']} "
          f"invalid_cloud={count['invalid_cloud']} projection_error={count['projection_error']}")
    passed = (rgb_hz >= args.min_rgb_hz and cloud_hz >= args.min_cloud_hz
              and ratios >= args.min_pair_ratio and skew <= args.max_skew_ms + 0.001 and drop == 0
              and count["cloud_tf"] == count["camera_tf"] == count["invalid_cloud"] == count["projection_error"] == 0)
    print("PASS" if passed else "FAIL")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
