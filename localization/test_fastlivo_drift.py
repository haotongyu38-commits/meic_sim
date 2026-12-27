# -*- coding: utf-8 -*-
"""FAST-LIVO（相机-雷达-惯性融合）在仿真上的漂移量化。

启动仿真 + 桥 + FAST-LIVO，驱动 BR 前进一段，记录 FAST-LIVO /path 与仿真里程计
/br_robot/odom，计算首末位移的漂移（严格分离：估计轨迹 vs 真值，仅离线对照）。
"""
import os
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node

ROOT = "/data/workspace/meic_sim"
sys.path.insert(0, ROOT)


def _launch():
    env = dict(os.environ, ROS_DOMAIN_ID="99", NUWA_HEADLESS="1", NUWA_NATIVE_LIDAR="1")
    sim = subprocess.Popen(
        ["python3", "mujoco/nuwa_simulator.py"], cwd="/data/workspace/nuwa_robotics",
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2)
    bridge = subprocess.Popen(
        ["python3",
         "/data/workspace/nuwa_robotics/ros2/install/lib/nuwa_gazebo/mujoco_ros_bridge.py",
         "--ros-args", "-p", "use_cmd_vel_mux:=false"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(5)
    livo = subprocess.Popen(
        ["ros2", "run", "fast_livo", "fastlivo_mapping", "--ros-args",
         "-r", "/camera/image_raw:=/br_robot/camera/image_raw",
         "-r", "/livox/lidar:=/br_robot/livox/lidar",
         "-r", "/livox/imu:=/br_robot/imu/data",
         "--params-file", "/data/workspace/fastlivo_ws/src/fast_livo/config/mid_360.yaml",
         "--params-file", "/data/workspace/fastlivo_ws/src/fast_livo/config/camera_pinhole_usr.yaml"],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(8)
    return sim, bridge, livo


class DriftNode(Node):
    def __init__(self):
        super().__init__("fastlivo_drift")
        self.livo_path = None
        self.odom_first = None
        self.odom_last = None
        self.path_first = None
        self.path_last = None
        self.create_subscription(Path, "/path", self._path_cb, 10)
        self.create_subscription(Odometry, "/br_robot/odom", self._odom_cb, 10)
        self.cmd = self.create_publisher(Twist, "/cmd_vel/br", 10)

    def _path_cb(self, m: Path):
        if m.poses:
            self.path_last = m.poses[-1].pose.position
            if self.path_first is None:
                self.path_first = m.poses[0].pose.position

    def _odom_cb(self, m: Odometry):
        self.odom_last = m.pose.pose.position
        if self.odom_first is None:
            self.odom_first = m.pose.pose.position

    def drive(self, vx, dur):
        t = Twist()
        t.linear.x = vx
        end = time.time() + dur
        while time.time() < end:
            self.cmd.publish(t)
            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(0.05)


def main():
    sim, bridge, livo = _launch()
    try:
        rclpy.init()
        node = DriftNode()
        # 静置让 FAST-LIVO 初始化
        end = time.time() + 4
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        node.drive(0.4, 2.5)  # 前进 ~1m
        end = time.time() + 3
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

        odom_dx = node.odom_last.x - node.odom_first.x
        odom_dy = node.odom_last.y - node.odom_first.y
        livo_dx = node.path_last.x - node.path_first.x
        livo_dy = node.path_last.y - node.path_first.y
        import math
        odom_norm = math.hypot(odom_dx, odom_dy)
        livo_norm = math.hypot(livo_dx, livo_dy)
        drift = abs(livo_norm - odom_norm) / max(1e-6, odom_norm)
        print(json_result := {
            "odom_delta_m": round(odom_norm, 3),
            "livo_delta_m": round(livo_norm, 3),
            "drift_pct": round(drift * 100, 1),
            "livo_first": [round(v, 3) for v in (node.path_first.x, node.path_first.y)],
            "livo_last": [round(v, 3) for v in (node.path_last.x, node.path_last.y)],
        })
    finally:
        for p in (sim, bridge, livo):
            try:
                p.kill()
            except Exception:
                pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
