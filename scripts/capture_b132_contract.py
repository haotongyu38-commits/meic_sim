#!/usr/bin/env python3
"""Capture real EightTowerWorld observations and synchronized map-to-BR TF."""

import argparse
from collections import deque
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from physim.nvwa_b132_bridge import load_site_map, observation_from_b132_world


def valid_stamp(ns, now, last):
    return 0 < ns <= now and ns > last and now-ns <= 500_000_000


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--topic", default="/br/world/eight_towers")
    ap.add_argument("--map-frame", default="map")
    ap.add_argument("--base-frame", default="br_robot/base_link")
    ap.add_argument("--site-map", type=Path)
    ap.add_argument("--seconds", type=float, default=15.)
    ap.add_argument("--use-sim-time", action="store_true")
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--publish", help="Optional ROS std_msgs/String topic for timestamped tower evidence")
    args = ap.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        ap.error("--seconds must be positive")
    import rclpy
    from nvwa_interfaces.msg import EightTowerWorld
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from rosidl_runtime_py.convert import message_to_ordereddict
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"] if args.use_sim_time else [])
    node = rclpy.create_node("meic_b132_capture")
    from std_msgs.msg import String
    publisher = node.create_publisher(String, args.publish, 1) if args.publish else None
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    site_map = load_site_map(args.site_map)
    counts = dict(received=0, tf_missing=0, stamp_missing=0, rejected=0, valid=0, visible=0)
    pending = deque()
    last_ns = 0
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as f:
        def capture(msg):
            counts["received"] += 1
            world_stamp = Time.from_msg(msg.header.stamp)
            if world_stamp.nanoseconds == 0:
                counts["stamp_missing"] += 1
                return
            if len(pending) >= 16:
                pending.popleft()
                counts["tf_missing"] += 1
            pending.append((msg, world_stamp, time.monotonic()))

        def process(msg, world_stamp):
            nonlocal last_ns
            now = node.get_clock().now().nanoseconds
            if world_stamp.nanoseconds > now and world_stamp.nanoseconds-now <= 100_000_000:
                return False
            if not valid_stamp(world_stamp.nanoseconds, now, last_ns):
                counts["rejected"] += 1
                return True
            try:
                t = buffer.lookup_transform(args.map_frame, args.base_frame, world_stamp).transform
            except TransformException:
                return False
            q = t.rotation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            raw = message_to_ordereddict(msg)
            obs = observation_from_b132_world(raw, id_map=site_map, map_frame=args.map_frame,
                                             base_xy=(t.translation.x, t.translation.y), yaw=yaw,
                                             now_s=node.get_clock().now().nanoseconds * 1e-9)
            last_ns = world_stamp.nanoseconds
            if publisher:
                # Do not publish the bridge's placeholder robot/cargo state as observations.
                payload = dict(stamp_ns=last_ns, frame=args.map_frame, towers=obs["towers"])
                publisher.publish(String(data=json.dumps(payload, allow_nan=False)))
            counts["valid"] += 1
            counts["visible"] += int(any(x["visible"] for x in obs["towers"]))
            f.write(json.dumps({"stamp_ns": world_stamp.nanoseconds, "world": raw, "observation": obs},
                               ensure_ascii=False, allow_nan=False) + "\n")
            f.flush()
            return True

        sub = node.create_subscription(EightTowerWorld, args.topic, capture, qos_profile_sensor_data)
        deadline = time.monotonic() + args.seconds
        try:
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.01)
                # Single-threaded executor: never block the TF callbacks.
                for _ in range(len(pending)):
                    msg, stamp, arrival = pending.popleft()
                    if not process(msg, stamp):
                        if time.monotonic()-arrival < .15:
                            pending.append((msg, stamp, arrival))
                        else:
                            counts["tf_missing"] += 1
        finally:
            node.destroy_subscription(sub)
            listener.unregister()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    print(json.dumps(counts, ensure_ascii=False))
    return int(counts["visible"] == 0)


if __name__ == "__main__":
    sys.exit(main())
