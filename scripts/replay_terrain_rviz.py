#!/usr/bin/env python3
"""Publish recorded MuJoCo terrain evidence to RViz2 with independent topics."""

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("record", type=Path)
    parser.add_argument("--rviz", action="store_true", help="Open the repository RViz2 config")
    args = parser.parse_args()
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path as RosPath
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header

    data = json.loads(args.record.read_text(encoding="utf-8"))
    if data.get("schema") != "meic_sim.terrain_evidence.v1":
        parser.error("expected scripts/run_terrain_evidence.py output")
    rclpy.init(args=[])
    node = rclpy.create_node("meic_terrain_recording")
    gui = None
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    header = Header(frame_id=data["frame"])
    publishers = []

    def path(topic, points):
        msg = RosPath(header=header)
        for i, p in enumerate(points):
            if len(points) > 1:
                a, b = (points[i-1], p) if i else (p, points[1])
                yaw = math.atan2(b[1]-a[1], b[0]-a[0])
            else:
                yaw = 0.
            pose = PoseStamped(header=header)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = p[:3]
            pose.pose.orientation.z = math.sin(yaw/2)
            pose.pose.orientation.w = math.cos(yaw/2)
            msg.poses.append(pose)
        publishers.append((node.create_publisher(RosPath, topic, qos), msg))

    path("/meic/recorded/path_2p5d", data["path_2p5d"])
    path("/meic/recorded/path_local", data["path_local"])
    path("/meic/recorded/path_actual", [f["xyz"] for f in data["frames"]])
    path("/meic/recorded/path_estimated", [f["estimate"] for f in data["frames"]])
    for topic, points in (("/meic/recorded/elevation", data["elevation"]),
                          ("/meic/recorded/scan", data["last_track_scan"])):
        publishers.append((node.create_publisher(PointCloud2, topic, qos), create_cloud_xyz32(header, points)))

    def publish():
        now = node.get_clock().now().to_msg()
        for pub, msg in publishers:
            msg.header.stamp = now
            if isinstance(msg, RosPath):
                for pose in msg.poses:
                    pose.header.stamp = now
            pub.publish(msg)

    try:
        if args.rviz:
            config = Path(__file__).resolve().parents[1] / "config/terrain_evidence.rviz"
            gui = subprocess.Popen(["rviz2", "-d", str(config), "-f", data["frame"]])
        publish()
        node.create_timer(1., publish)
        node.get_logger().info(f'Recorded {data["direction"]}: {data["metrics"]["outcome"]}. '
                               'Live Nav2 paths retain their original topics.')
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if gui and gui.poll() is None:
            gui.terminate()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
