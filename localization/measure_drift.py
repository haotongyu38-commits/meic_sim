# -*- coding: utf-8 -*-
"""FAST-LIVO 漂移量化测量节点（仅测量，不负责启动仿真/桥/算法）。

前提：sim + bridge + fastlivo_mapping 已在运行（见
physim/scripts/run_fastlivo_drift.sh）。本节点：

1. 订阅 /br_robot/odom（仿真真值里程计，仅离线对照）与 /path（FAST-LIVO 估计）。
2. 记录首末位移，驱动 BR 前进一段。
3. 计算漂移 = |估计位移 - 真值位移| / 真值位移。

严格分离：估计轨迹(/path) 与真值(/br_robot/odom) 只在本测量脚本里做离线对照，
任何控制器/决策不消费真值。
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node


class DriftNode(Node):
    def __init__(self):
        super().__init__("fastlivo_drift")
        self.odom_first = None
        self.odom_last = None
        self.path_first = None
        self.path_last = None
        self.create_subscription(Odometry, "/br_robot/odom", self._odom_cb, 10)
        self.create_subscription(Path, "/path", self._path_cb, 10)
        self.cmd = self.create_publisher(Twist, "/cmd_vel/br", 10)

    def _odom_cb(self, m: Odometry):
        self.odom_last = m.pose.pose.position
        if self.odom_first is None:
            self.odom_first = m.pose.pose.position

    def _path_cb(self, m: Path):
        if m.poses:
            self.path_last = m.poses[-1].pose.position
            if self.path_first is None:
                self.path_first = m.poses[0].pose.position

    def spin(self, dur):
        end = time.time() + dur
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def drive(self, vx, dur):
        t = Twist()
        t.linear.x = vx
        end = time.time() + dur
        while time.time() < end:
            self.cmd.publish(t)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.05)


def main():
    rclpy.init()
    node = DriftNode()

    # 等待 /path 与 /odom 首样本（FAST-LIVO 需若干秒初始化）
    for _ in range(400):
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.odom_first is not None and node.path_first is not None:
            break
        time.sleep(0.05)
    if node.path_first is None:
        print("ERROR: 未收到 /path（FAST-LIVO 未输出轨迹），请检查算法是否已初始化")
        node.destroy_node()
        rclpy.shutdown()
        return 1

    node.drive(0.4, 8.0)   # BR 四舵轮实际前进速度远低于指令，延长驱动以增大基线
    node.spin(3.0)         # 让估计收敛到终点

    o0, o1 = node.odom_first, node.odom_last
    p0, p1 = node.path_first, node.path_last
    odom_dx = o1.x - o0.x
    odom_dy = o1.y - o0.y
    livo_dx = p1.x - p0.x
    livo_dy = p1.y - p0.y
    odom_norm = math.hypot(odom_dx, odom_dy)
    livo_norm = math.hypot(livo_dx, livo_dy)
    drift = abs(livo_norm - odom_norm) / max(1e-6, odom_norm)

    print("=" * 56)
    print("FAST-LIVO 漂移量化（估计轨迹 /path vs 真值 /br_robot/odom）")
    print("=" * 56)
    print(f"真值位移   : {odom_norm:.3f} m  (dx={odom_dx:+.3f}, dy={odom_dy:+.3f})")
    print(f"估计位移   : {livo_norm:.3f} m  (dx={livo_dx:+.3f}, dy={livo_dy:+.3f})")
    print(f"漂移       : {drift * 100:.2f} %")
    print("=" * 56)
    print("说明：短基线/慢速下该值主要反映 VIO 初始化与合成场景纹理不足，")
    print("      建议增大驱动时长或换更富纹理场景后再取稳定值。")

    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
