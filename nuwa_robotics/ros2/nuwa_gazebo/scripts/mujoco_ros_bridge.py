#!/usr/bin/env python3
"""仿真↔ROS 桥：把 MuJoCo 仿真对象成 ROS 话题（系统 Python 3.10）。

文件作用
--------
* 上行：把仿真状态转成标准 ROS 消息——``LaserScan``、``PointCloud2``、
  Livox ``CustomMsg``、``Imu``、``Odometry``、相机 ``Image``/``CameraInfo``，
  以及**仅用于评估**的真值话题 ``sim_ground_truth``（不参与任何定位/TF）。
* 下行：订阅速度指令并写入仿真。**手动源是 ``/cmd_vel/{tr,br}``**，
  另有 ``/tr_robot/cmd_vel_nav2`` 与 ``/tr_robot/cmd_vel_3d``；
  ``use_cmd_vel_mux`` 参数控制是否接受 nav2/3d 源。

必须知道的三个坑
----------------
1. **IMU 单位契约不同**：``/imu/fastlio`` 按 FAST-LIO2 fork 的 x10 约定下发
   （加速度 /10），``/imu/pointlio`` 按 g 为单位下发（加速度 /9.81）。
   混用会产生 0.19 m/s² 竖向偏差与米级假漂移。
2. **速度源话题前缀不是同一个**：数据话题在 ``/tr_robot/…``，
   而手动速度源是 ``/cmd_vel/tr``。发到 ``/cmd_vel/tr_robot`` 车不会动。
3. 相机内参由 ``fovy`` 推出，图像时间戳取渲染时刻（不是收包时刻）。

用法
----
    ros2 run nuwa_gazebo mujoco_ros_bridge.py --ros-args -p use_cmd_vel_mux:=false
    # 正常由 ros2 launch nuwa_gazebo nuwa_mujoco_bringup.launch.py 启动

原始英文说明
------------
ROS2 bridge for mujoco/nuwa_simulator.py (system Python 3.10)."""

from __future__ import annotations

import base64
import io
import collections
import json
import math
import socket
import threading
import time

import numpy as np
from PIL import Image as PILImage
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import (
    CameraInfo,
    Image,
    Imu,
    JointState,
    LaserScan,
    PointCloud2,
    PointField,
)
from std_msgs.msg import Float32MultiArray, MultiArrayDimension, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from livox_ros_driver2.msg import CustomMsg, CustomPoint


PORT = 8765
ROBOTS = ("tr", "br")
# MuJoCo starts the two robots in the official field start zones. Point-LIO
# initializes its local odom at the first scan (the tracking robot's start
# pose), while the static field map is expressed in competition/world meters.
TR_START_X = -4.75
TR_START_Y = -5.15
BR_START_X = 4.75
BR_START_Y = -5.15
# 每台车自己的出生点，odom 偏移与 map 锚点都用它
START_POSE = {"tr": (TR_START_X, TR_START_Y), "br": (BR_START_X, BR_START_Y)}


def quat_wxyz_to_rotmat(quat):
    """MuJoCo's [w,x,y,z] quaternion, body/local -> world rotation."""
    w, x, y, z = np.asarray(quat, dtype=np.float64)
    return np.asarray([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)


def pointcloud(points, stamp, frame):
    data = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame
    msg.height, msg.width = 1, len(data)
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step, msg.row_step = 12, 12 * len(data)
    msg.is_dense = True
    msg.data = data.tobytes()
    return msg


def rotate_points_wxyz(points, quat):
    """Rotate N x 3 points by MuJoCo's w/x/y/z quaternion."""
    w, x, y, z = (float(value) for value in quat)
    rotation = np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float32)
    return np.asarray(points, dtype=np.float32) @ rotation.T


def livox_cloud(cloud, stamp, frame):
    """Build PB2025 Point-LIO's native Livox CustomMsg.

    ``cloud`` is x/y/z/offset_time_ns/line/tag in the real MID-360 ray
    order.  This deliberately does not synthesize Velodyne rings or times.
    """
    message = CustomMsg()
    message.header.stamp = stamp
    message.header.frame_id = frame
    message.timebase = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    message.lidar_id = 0
    message.rsvd = [0, 0, 0]
    message.points = []
    for row in cloud:
        point = CustomPoint()
        point.offset_time = int(max(0.0, min(99_999_999.0, row[3] * 1.0e9)))
        point.x, point.y, point.z = float(row[0]), float(row[1]), float(row[2])
        point.reflectivity = 100
        point.tag = int(row[5])
        point.line = int(row[4])
        message.points.append(point)
    message.point_num = len(message.points)
    return message


def velodyne_cloud(cloud, stamp, frame):
    """PB2025 simulation PointXYZIRT layout (x/y/z/intensity/ring/time).

    PCL's PointXYZIRT is 32-byte aligned: xyz at 0/4/8, intensity at 16,
    ring at 20 and time at 24.  Publishing this exact layout avoids relying
    on a second converter node and lets Point-LIO deserialize the same point
    type used by ``ign_sim_pointcloud_tool`` in ros_ws.
    """
    rows = np.asarray(cloud, dtype=np.float32).reshape((-1, 6))
    dtype = np.dtype({
        "names": ("x", "y", "z", "intensity", "ring", "time"),
        "formats": ("<f4", "<f4", "<f4", "<f4", "<u2", "<f4"),
        "offsets": (0, 4, 8, 16, 20, 24),
        "itemsize": 32,
    })
    packed = np.zeros(len(rows), dtype=dtype)
    if len(rows):
        packed["x"], packed["y"], packed["z"] = rows[:, 0], rows[:, 1], rows[:, 2]
        packed["intensity"] = 100.0
        packed["ring"] = np.clip(rows[:, 4], 0, 31).astype(np.uint16)
        timestamps = rows[:, 3]
        # KISS-ICP normalizes every PointCloud2 time field before its deskew
        # setting is consulted.  A coherent MuJoCo snapshot used to give all
        # points the same 1 us stamp, making that normalization divide by
        # zero.  Publish a conventional Velodyne scan phase for wire-format
        # compatibility; KISS deskew remains disabled in nuwa_kiss_icp.yaml,
        # so these phases never invent per-point motion.  Native Livox data
        # keeps the simulator's original offsets for Point-LIO experiments.
        if len(timestamps) > 1 and float(np.ptp(timestamps)) < 1.0e-9:
            timestamps = np.linspace(0.0, 0.1, len(timestamps), endpoint=False,
                                     dtype=np.float32)
        packed["time"] = timestamps
    message = PointCloud2()
    message.header.stamp, message.header.frame_id = stamp, frame
    message.height, message.width = 1, len(rows)
    message.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=16, datatype=PointField.FLOAT32, count=1),
        PointField(name="ring", offset=20, datatype=PointField.UINT16, count=1),
        PointField(name="time", offset=24, datatype=PointField.FLOAT32, count=1),
    ]
    message.is_bigendian = False
    message.point_step, message.row_step = 32, 32 * len(rows)
    message.is_dense, message.data = True, packed.tobytes()
    return message


class MujocoRosBridge(Node):
    def __init__(self):
        super().__init__("nuwa_mujoco_ros_bridge")
        self.declare_parameter("publish_map_camera_init", True)
        self.declare_parameter("lio_world_frame", "camera_init")
        self.declare_parameter("mapping_mode", False)
        self.declare_parameter("wheel_leg", False)
        self.declare_parameter("relocalize", False)
        self.declare_parameter("use_gicp", False)
        self.declare_parameter("external_localization", False)
        # 必须与实际加载的场景 XML（nuwa_go2_field.xml）里 br_camera 的
        # fovy 一致，内参由此解析式推导，不再手写。注意旧 build_wheel_leg_scene.py
        # 用的是 fovy=60，但 sim 实际加载 nuwa_go2_field.xml（fovy=52），
        # 两者不一致会导致 CameraInfo 内参与真实渲染对不上。
        self.declare_parameter("camera_fovy_deg", 52.0)
        self.declare_parameter("use_cmd_vel_mux", False)
        self.publish_map_camera_init = bool(self.get_parameter("publish_map_camera_init").value)
        self.lio_world_frame = str(self.get_parameter("lio_world_frame").value)
        self.mapping_mode = bool(self.get_parameter("mapping_mode").value)
        self.camera_fovy_deg = float(self.get_parameter("camera_fovy_deg").value)
        self.use_cmd_vel_mux = bool(self.get_parameter("use_cmd_vel_mux").value)
        self.wheel_leg = bool(self.get_parameter("wheel_leg").value)
        self.relocalize = bool(self.get_parameter("relocalize").value)
        self.use_gicp = bool(self.get_parameter("use_gicp").value)
        self.external_localization = bool(
            self.get_parameter("external_localization").value)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        self.sock.bind(("127.0.0.1", 8766))
        self.sim_addr = ("127.0.0.1", PORT)
        self.sock.sendto(json.dumps({"type": "hello"}).encode(), self.sim_addr)
        self.latest = {}
        self.latest_state_stamp = 0.0
        self.state_version = 0
        self.published_state_version = -1
        self.latest_scans = {}
        self.latest_scan_stamp = {name: 0.0 for name in ROBOTS}
        self.scan_chunks = {}
        self.scan_version = {name: 0 for name in ROBOTS}
        self.image_version = {name: 0 for name in ROBOTS}
        self.image_stamps = {name: 0.0 for name in ROBOTS}
        self.published_scan_version = {name: -1 for name in ROBOTS}
        self.published_image_version = {name: -1 for name in ROBOTS}
        # ---- 调试宽视场点云（/tr_robot/debug_scan）的独立缓冲 ----------------
        # 与 latest_scans 完全分开：正式点云喂 LIO，宽视场只给 RViz/地形看。
        self.latest_wide = {}
        self.wide_stamps = {name: 0.0 for name in ROBOTS}
        self.wide_version = {name: 0 for name in ROBOTS}
        self.published_wide_version = {name: -1 for name in ROBOTS}
        self.wide_chunks = {}
        self.latest_images = {}
        self.lock = threading.Lock()
        self.pubs = {}
        self.cmd = {}
        self.last_3d_cmd = {name: 0.0 for name in ROBOTS}
        self.active_3d_cmd = {name: False for name in ROBOTS}
        # Teleop publishes at 20 Hz, while Nav2's smoother also emits a
        # zero command when it has no active goal.  Without a priority bit,
        # that idle Nav2 stream overwrites keyboard commands before they reach
        # the MuJoCo controller.
        self.last_manual_cmd = {name: 0.0 for name in ROBOTS}
        self.logged_manual_cmd = {name: False for name in ROBOTS}
        self.logged_3d_cmd = False
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        static_transforms = []
        for name in ROBOTS:
            prefix = f"/{name}_robot"
            self.pubs[name] = {
                "scan": self.create_publisher(LaserScan, f"{prefix}/scan", 10) if name == "tr" else None,
                "points": self.create_publisher(PointCloud2, f"{prefix}/points", 10) if name == "tr" else None,
                "livox": self.create_publisher(CustomMsg, f"{prefix}/livox/lidar", 10),
                "velodyne": self.create_publisher(PointCloud2, f"{prefix}/velodyne_points", 10),
                # 宽视场调试点云：仰角 -45..+20，能看见地面/坡道/台阶立面。
                # 只用于可视化，**不要**接进任何 LIO 或代价地图链路。
                "debug_scan": self.create_publisher(PointCloud2, f"{prefix}/debug_scan", 10) if name == "tr" else None,
                "image": self.create_publisher(Image, f"{prefix}/camera/image_raw", 10) if name == "br" else None,
                "info": self.create_publisher(CameraInfo, f"{prefix}/camera/camera_info", 10) if name == "br" else None,
                "imu": self.create_publisher(Imu, f"{prefix}/imu/data", 10),
                "imu_fastlio": self.create_publisher(Imu, f"{prefix}/imu/fastlio", 10) if name == "tr" else None,
                "imu_pointlio": self.create_publisher(Imu, f"{prefix}/imu/pointlio", 10) if name == "tr" else None,
                "odom": self.create_publisher(Odometry, f"{prefix}/odom", 10),
                "odometry": self.create_publisher(Odometry, f"{prefix}/odometry", 10),
                # Diagnostic-only simulator truth.  It never broadcasts TF
                # and is not consumed by localization or Nav2, so estimator
                # accuracy can be measured without feeding truth back in.
                "ground_truth": self.create_publisher(
                    Odometry, f"{prefix}/sim_ground_truth", 10
                ) if name == "tr" else None,
                # Simulator joint truth is diagnostic-only.  It lets the
                # deployment controller's leg oscillation be evaluated with
                # RMS / peak metrics instead of subjective RViz inspection.
                "joint_states": self.create_publisher(
                    JointState, f"{prefix}/joint_states_sim", 10
                ),
                "controller_diagnostics": self.create_publisher(
                    Float32MultiArray, f"{prefix}/controller_diagnostics", 10
                ),
            }
            static_transforms.extend(self._static_frames(name))
            self.create_subscription(Twist, f"/cmd_vel/{name}",
                                     lambda msg, n=name: self._cmd(n, msg, "manual"), 10)
            # Do not subscribe to /tr_robot/cmd_vel here. That topic is the
            # Nav2 controller's *unsmoothed* output; velocity_smoother already
            # republishes the authoritative stream on cmd_vel_nav2 below.
            # Treating both as independent inputs made the raw Nav2 stream
            # look like a manual override and caused command-source fights.
        # Standard Nav2 output.  Keep this distinct from the keyboard topic
        # so a planner owns the command only while a navigation goal is live.
        self.create_subscription(Twist, "/tr_robot/cmd_vel_nav2",
                                 lambda msg: self._cmd("tr", msg, "nav2"), 10)
        self.create_subscription(Twist, "/tr_robot/cmd_vel_3d",
                                 lambda msg: self._cmd("tr", msg, "3d"), 10)
        # 显式仲裁节点（nuwa_cmd_vel_mux）的唯一出口。启用后直连的 nav2/3d
        # 输入被忽略，避免「时间窗谦让」在拐角处误判释放。
        for _name in ROBOTS:
            self.create_subscription(
                Twist, f"/cmd_vel/{_name}_safe",
                lambda msg, n=_name: self._cmd(n, msg, "mux"), 10)
        # IMU 邮箱：接收线程只入队，**不 publish**。
        # 原因（实测）：接收线程里直接 publish IMU（100 Hz）与执行器线程里的
        # 0.005 s publish 定时器（点云 11468 点、TF、里程计）并发推中间件，
        # 会互相卡在底层锁上——现象是定时器触发 3 次后永久停摆、进程仍活、
        # UDP 仍在被消费但话题全无数据。
        # 现在改为：接收线程只入队，执行器在 publish() 里统一取出发布，
        # 全进程只有执行器一个线程 publish。
        # maxlen 用于兜底：万一执行器落后，丢最旧的 IMU 而不是无限增长。
        self.pending_imu = collections.deque(maxlen=4000)
        self.receiver = threading.Thread(target=self._receive, daemon=True)
        self.receiver.start()
        # IMU/odometry at 200 Hz for Point-LIO; clouds and images are only
        # forwarded when a new simulator frame arrives (10/20 Hz).
        self.timer = self.create_timer(0.005, self.publish)
        self.hello_timer = self.create_timer(0.5, self._send_hello)
        self.static_tf.sendTransform(static_transforms)
        self.logged_state = False
        self.logged_scan = False
        self.get_logger().info("MuJoCo bridge ready: /cmd_vel/tr and /cmd_vel/br")

    def _send_hello(self):
        try:
            self.sock.sendto(b'{"type":"hello"}', self.sim_addr)
        except OSError as exc:
            self.get_logger().error(f"MuJoCo UDP hello failed: {exc}")

    def _static_frames(self, name):
        prefix = f"{name}_robot"
        result = []
        imu_xyz = (0.0, 0.0, 0.10) if self.wheel_leg else (-0.02557, 0.0, 0.04232)
        lidar_xyz = (0.22, 0.0, 0.36)
        for child, xyz, quat in (
            (f"{prefix}/imu", imu_xyz, (1.0, 0.0, 0.0, 0.0)),
        ):
            tf = TransformStamped()
            tf.header.frame_id = f"{prefix}/base_link"
            tf.child_frame_id = child
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
            tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z = quat
            result.append(tf)
        # PB2025/Nav2 publishes odom -> base_footprint. Keep the robot model
        # below that frame instead of publishing the reverse relationship.
        tf = TransformStamped()
        tf.header.frame_id = f"{prefix}/base_footprint"
        tf.child_frame_id = f"{prefix}/base_link"
        tf.transform.rotation.w = 1.0
        result.append(tf)
        if name == "tr" and not self.relocalize and not self.external_localization:
            # The preloaded PB2025 navigation map and the simulator world use
            # the same origin. This is the static global localization anchor;
            # terrain_analysis still supplies live obstacle updates.
            tf = TransformStamped()
            tf.header.frame_id = "map"
            tf.child_frame_id = "odom"
            tf.transform.translation.x = TR_START_X
            tf.transform.translation.y = TR_START_Y
            tf.transform.rotation.w = 1.0
            result.append(tf)
        if name == "tr" and self.relocalize and not self.external_localization:
            # FAST-LIO's lidar_odom is the local LiDAR odometry origin in the
            # PB2025 contract. The relocalizer publishes map -> lidar_odom; connect that local
            # frame to Nav2's odom without adding a second map anchor.
            tf = TransformStamped()
            tf.header.frame_id = self.lio_world_frame
            tf.child_frame_id = "odom"
            tf.transform.rotation.w = 1.0
            result.append(tf)
        if name == "tr" and self.mapping_mode:
            # Point-LIO owns camera_init -> aft_mapped. This fixed link
            # completes the mapping tree without a second moving parent.
            tf = TransformStamped()
            tf.header.frame_id = "aft_mapped"
            tf.child_frame_id = f"{prefix}/base_footprint"
            tf.transform.rotation.w = 1.0
            result.append(tf)
        if name == "tr":
            tf = TransformStamped()
            tf.header.frame_id = f"{prefix}/base_link"
            tf.child_frame_id = f"{prefix}/lidar"
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = lidar_xyz
            tf.transform.rotation.w = 1.0
            result.append(tf)
        if name == "br":
            # Keep this ROS camera frame exactly aligned with ``br_camera``
            # in build_wheel_leg_scene.py.  BR's chassis has yaw=pi at its
            # right-hand start zone, so local +X is into the competition
            # field.  MuJoCo cameras look along local -Z; the xyaxes below
            # make that direction local +X.
            tf = TransformStamped()
            tf.header.frame_id = f"{prefix}/base_link"
            tf.child_frame_id = f"{prefix}/camera_link"
            tf.transform.translation.x = 0.42
            tf.transform.translation.z = 0.20
            # xyaxes=(-Y,+Z), so the optical frame looks along chassis +X
            # and image +Y remains chassis/world up (not upside-down).
            # REP-103 光学系：z_cam 指机身 +X（前）、y_cam 指机身 -Z（下）。
            # 旧四元数 (-0.5,-0.5,0.5,0.5) 给出 z_cam=(-1,0,0)，等于相机朝车尾，
            # 任何 PnP 结果转进 base_link 都会前后颠倒。
            tf.transform.rotation.w = 0.5
            tf.transform.rotation.x = -0.5
            tf.transform.rotation.y = 0.5
            tf.transform.rotation.z = -0.5
            result.append(tf)
        if name == "tr":
            # PB2025 Point-LIO publishes cloud_registered_body with the
            # literal frame name "body".  Keep that frame tied to the
            # tracking robot's IMU/base for the relocalizer.  The br robot is
            # not fed to the relocalizer, so it does not create a duplicate
            # "body" TF publisher.
            tf = TransformStamped()
            tf.header.frame_id = f"{prefix}/base_link"
            tf.child_frame_id = "body"
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = imu_xyz
            tf.transform.rotation.w = 1.0
            result.append(tf)
            # PB2025's navigation parameters use these unprefixed frame IDs
            # inside the /tr_robot namespace.
            tf = TransformStamped()
            tf.header.frame_id = "base_footprint"
            tf.child_frame_id = "front_mid360"
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = lidar_xyz
            tf.transform.rotation.w = 1.0
            result.append(tf)
            # In simulation the spawn pose is known exactly. Keep a
            # deterministic map anchor unless the experimental prior-cloud
            # relocalizer is explicitly enabled; a failed GICP registration
            # must not leave Nav2 in a disconnected TF tree.
            if (not self.external_localization and self.publish_map_camera_init
                    and (not self.relocalize or not self.use_gicp)):
                tf = TransformStamped()
                tf.header.frame_id = "map"
                tf.child_frame_id = self.lio_world_frame
                # FAST-LIO's local odometry frame is local to the tracking robot's
                # start pose, just like its odom output. Align it with the
                # official field/map frame so cloud_registered and
                # terrain_map are rendered on top of each other.
                tf.transform.translation.x = TR_START_X
                tf.transform.translation.y = TR_START_Y
                tf.transform.rotation.w = 1.0
                result.append(tf)
        return result

    def _cmd(self, name, msg, source="manual"):
        now = time.monotonic()
        if self.use_cmd_vel_mux and source in ("nav2", "3d"):
            # 仲裁交给 nuwa_cmd_vel_mux；这里只接受它整形后的命令
            return
        # source == "mux"：仲裁节点已经做完斜坡与稳定度降额，这里只需要
        # 走完下面的物理限幅并下发，不再参与前端仲裁。
        # The 3-D planner is the authority while it is actively following a
        # route. Nav2's 2-D controller otherwise overwrites the stair-aware
        # command at 20 Hz and pulls the robot back toward a wall.
        if source == "nav2":
            # A 3-D route owns the chassis while it is active. Do not let
            # Nav2's zero/2-D stream fight it, but never rate-limit the 3-D
            # stream itself: the previous combined condition discarded every
            # 3-D update for 0.45 s and caused visible walk-stop-walk motion.
            if self.active_3d_cmd[name] and now - self.last_3d_cmd[name] < 0.45:
                return
            # A live keyboard is an explicit operator override.
            if now - self.last_manual_cmd[name] < 0.45:
                return
        elif source == "3d":
            if now - self.last_manual_cmd[name] < 0.45:
                return
            moving_3d = abs(msg.linear.x) > 0.01 or abs(msg.angular.z) > 0.01
            # The planning-only 3-D node publishes an idle zero Twist at its
            # control rate. Forwarding that stream used to overwrite every
            # Nav2 command at the simulator, so paths were visible while the
            # chassis crawled straight. A live 3-D command owns the base; its
            # first zero releases the base and stops it once, subsequent idle
            # zeros are ignored.
            if not moving_3d and not self.active_3d_cmd[name]:
                return
            self.active_3d_cmd[name] = moving_3d
        if source == "manual":
            self.last_manual_cmd[name] = now
            if not self.logged_manual_cmd[name]:
                self.get_logger().info(
                    f"Manual command accepted: robot={name} vx={msg.linear.x:.2f} wz={msg.angular.z:.2f}"
                )
                self.logged_manual_cmd[name] = True
        if source == "3d" and (abs(msg.linear.x) > 0.01 or abs(msg.angular.z) > 0.01):
            self.last_3d_cmd[name] = now
            if not self.logged_3d_cmd:
                self.get_logger().info(
                    f"3-D command accepted: vx={msg.linear.x:.2f}, wz={msg.angular.z:.2f}"
                )
                self.logged_3d_cmd = True
        # The deployed Go2 policy is a quadruped gait controller, not a
        # holonomic chassis.  Dropping lateral Twist prevents Nav2/teleop
        # from asking for a diagonal slide that the policy interprets badly.
        forward, yaw = float(msg.linear.x), float(msg.angular.z)
        # This wheel-legged base is non-holonomic, but Nav2's PB pursuit
        # controller intentionally emits forward + yaw together for an arc.
        # The old "yaw > 0.30 => forward = 0" gate rejected most of those
        # commands, so a valid path was visible while the chassis only
        # hunted its heading.  Bound the command to a gentle arc instead of
        # suppressing translation.  Very sharp turns still slow down.
        # The deployed distributional wheel-leg policy was trained with
        # yaw commands in [-0.8, +0.8] rad/s.  The old bridge clamp at 0.55
        # silently threw away the planner's requested turn rate, which made
        # 90-degree alignment visibly sluggish even though the policy and
        # simulator both accepted 0.8.
        yaw = max(-0.80, min(0.80, yaw))
        forward *= max(0.30, 1.0 - 0.80 * abs(yaw))
        packet = {"type": "cmd_vel", "robot": name,
                  "source": source, "stamp": now,
                  "cmd": [forward, 0.0, yaw]}
        self.sock.sendto(json.dumps(packet).encode(), self.sim_addr)

    def _receive(self):
        while rclpy.ok():
            try:
                data, _ = self.sock.recvfrom(65535)
                packet = json.loads(data.decode())
                if packet.get("type") == "state":
                    with self.lock:
                        self.latest = packet.get("robots", {})
                        self.latest_state_stamp = float(packet.get("stamp", time.time()))
                        self.state_version += 1
                    # Do not collapse the high-rate IMU stream into the
                    # bridge's GUI/sensor timer. The simulator can emit
                    # several fixed-step states while catching up after one
                    # render frame; FAST-LIO2 must receive every ordered IMU
                    # sample for correct propagation and deskewing.
                    # 只入队，发布交给执行器（见 pending_imu 的说明）
                    self.pending_imu.append(packet)
                elif packet.get("type") == "scan" and packet.get("robot") in ROBOTS:
                    with self.lock:
                        self.latest_scans[packet["robot"]] = packet.get("points", [])
                        self.latest_scan_stamp[packet["robot"]] = float(packet.get("stamp", time.time()))
                        self.scan_version[packet["robot"]] += 1
                elif packet.get("type") == "scan_chunk" and packet.get("robot") in ROBOTS:
                    robot = packet["robot"]
                    key = (robot, int(packet.get("frame", 0)))
                    total = int(packet.get("total", 0))
                    part = int(packet.get("part", -1))
                    if total <= 0 or part < 0 or part >= total:
                        continue
                    with self.lock:
                        # Keep only the current frame per robot: localhost UDP
                        # ordering is stable, and stale partial frames must not
                        # delay the following dense LiDAR cloud.
                        for old_key in [k for k in self.scan_chunks if k[0] == robot and k != key]:
                            del self.scan_chunks[old_key]
                        frame = self.scan_chunks.setdefault(key, {
                            "total": total, "parts": {},
                            "stamp": float(packet.get("stamp", time.time())),
                        })
                        if frame["total"] != total:
                            self.scan_chunks[key] = frame = {
                                "total": total, "parts": {},
                                "stamp": float(packet.get("stamp", time.time())),
                            }
                        frame["parts"][part] = packet.get("data", "")
                        if len(frame["parts"]) == total:
                            try:
                                raw = b"".join(base64.b64decode(frame["parts"][i]) for i in range(total))
                                cloud = np.frombuffer(raw, dtype=np.float32).reshape(-1, 6)
                                self.latest_scans[robot] = cloud
                                self.latest_scan_stamp[robot] = frame["stamp"]
                                self.scan_version[robot] += 1
                            except (ValueError, KeyError):
                                pass
                            del self.scan_chunks[key]
                elif packet.get("type") == "scan_wide_chunk" and packet.get("robot") in ROBOTS:
                    # 调试宽视场点云，逻辑与 scan_chunk 相同，但存到独立缓冲，
                    # 绝不覆盖喂给 LIO 的 latest_scans。
                    robot = packet["robot"]
                    key = (robot, int(packet.get("frame", 0)))
                    total_w = int(packet.get("total", 0))
                    part_w = int(packet.get("part", -1))
                    if total_w <= 0 or part_w < 0 or part_w >= total_w:
                        continue
                    with self.lock:
                        for old_key in [k for k in self.wide_chunks if k[0] == robot and k != key]:
                            del self.wide_chunks[old_key]
                        frame_w = self.wide_chunks.setdefault(key, {
                            "total": total_w, "parts": {},
                            "stamp": float(packet.get("stamp", time.time())),
                        })
                        if frame_w["total"] != total_w:
                            self.wide_chunks[key] = frame_w = {
                                "total": total_w, "parts": {},
                                "stamp": float(packet.get("stamp", time.time())),
                            }
                        frame_w["parts"][part_w] = packet.get("data", "")
                        if len(frame_w["parts"]) == total_w:
                            try:
                                raw_w = b"".join(base64.b64decode(frame_w["parts"][i])
                                                 for i in range(total_w))
                                cloud_w = np.frombuffer(raw_w, dtype=np.float32).reshape(-1, 6)
                                self.latest_wide[robot] = cloud_w
                                self.wide_stamps[robot] = frame_w["stamp"]
                                self.wide_version[robot] += 1
                            except (ValueError, KeyError):
                                pass
                            del self.wide_chunks[key]
                elif packet.get("type") == "image" and packet.get("robot") in ROBOTS:
                    with self.lock:
                        self.latest_images[packet["robot"]] = packet.get("image_jpeg", "")
                        self.image_stamps[packet["robot"]] = float(packet.get("stamp", 0.0))
                        self.image_version[packet["robot"]] += 1
            except (OSError, ValueError, json.JSONDecodeError) as exc:
                # **不要 return**。原先是 `return`，等于"收到一个无效包就永久退出
                # 接收线程"——之后点云/IMU/真值再无数据，而进程仍然活着、端口仍然绑定，
                # 从外部看就是"桥在跑但话题全空"（本项目为此排查了多轮）。
                # 实测：UDP 8766 积压持续增长（6 秒 +85 KB）而无人读取，
                # 桥日志里 "sensor state received" 只在第一帧出现（该日志本身是一次性的）。
                # 现在改为继续循环：单个坏包只计数并限频告警，不终止接收。
                self._recv_errors = getattr(self, "_recv_errors", 0) + 1
                if self._recv_errors % 200 == 1:
                    self.get_logger().warn(
                        f"MuJoCo UDP 收到无效数据（第 {self._recv_errors} 次，已忽略并继续）: {exc}")
                if isinstance(exc, OSError):
                    # 套接字本身不可用（被关闭等）才真正无法继续
                    self.get_logger().error(f"MuJoCo UDP 套接字不可用，接收线程退出: {exc}")
                    return
                continue

    def _publish_fastlio_imu(self, packet):
        robot = packet.get("robots", {}).get("tr")
        publisher = self.pubs.get("tr", {}).get("imu_fastlio")
        pointlio_publisher = self.pubs.get("tr", {}).get("imu_pointlio")
        if robot is None or publisher is None:
            return
        stamp = float(packet.get("stamp", 0.0))
        msg = Imu()
        msg.header.stamp = (Time(nanoseconds=int(stamp * 1e9)).to_msg()
                            if stamp > 0.0 else self.get_clock().now().to_msg())
        msg.header.frame_id = "tr_robot/imu"
        q = robot.get("orientation", [1.0, 0.0, 0.0, 0.0])
        msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = q
        av = robot.get("angular_velocity", [0.0, 0.0, 0.0])
        acc = robot.get("linear_acceleration", [0.0, 0.0, 9.81])
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = av
        # The installed liangheming/FASTLIO2_ROS2 fork multiplies incoming
        # acceleration by 10 internally. Compensate only on this private
        # input; /tr_robot/imu/data remains standard SI units.
        msg.linear_acceleration.x = acc[0] / 10.0
        msg.linear_acceleration.y = acc[1] / 10.0
        msg.linear_acceleration.z = acc[2] / 10.0
        msg.orientation_covariance[0] = 0.01
        msg.angular_velocity_covariance[0] = 0.01
        msg.linear_acceleration_covariance[0] = 0.05
        publisher.publish(msg)
        # Point-LIO's upstream MID-360 configuration expects acceleration in
        # exact g units and multiplies it by 9.81 internally.  The FAST-LIO2
        # fork above has a separate hard-coded x10 convention, so sharing its
        # 9.81/10 stream creates a 0.19 m/s^2 vertical bias and metres of
        # apparent map drift.  Keep the two compatibility contracts separate.
        if pointlio_publisher is not None:
            pointlio_msg = Imu()
            pointlio_msg.header = msg.header
            pointlio_msg.orientation = msg.orientation
            pointlio_msg.angular_velocity = msg.angular_velocity
            pointlio_msg.linear_acceleration.x = acc[0] / 9.81
            pointlio_msg.linear_acceleration.y = acc[1] / 9.81
            pointlio_msg.linear_acceleration.z = acc[2] / 9.81
            pointlio_msg.orientation_covariance = msg.orientation_covariance
            pointlio_msg.angular_velocity_covariance = msg.angular_velocity_covariance
            pointlio_msg.linear_acceleration_covariance = msg.linear_acceleration_covariance
            pointlio_publisher.publish(pointlio_msg)
        if not getattr(self, "logged_fastlio_imu", False):
            self.get_logger().info(
                "FAST-LIO IMU active: topic=/tr_robot/imu/fastlio stamp=%.6f acc=(%.3f,%.3f,%.3f)" % (
                    stamp, msg.linear_acceleration.x, msg.linear_acceleration.y,
                    msg.linear_acceleration.z))
            self.logged_fastlio_imu = True

    def _diag(self, message: str) -> None:
        """前几次 publish 的逐段打点。用于定位"定时器只触发一次"卡在哪一句。"""
        if getattr(self, "_publish_calls", 0) <= 3:
            self.get_logger().info(f"[diag-step] {message}")

    def publish(self):
        # 打点：确认 0.005 s 的发布定时器到底有没有在触发。
        # 本项目遇到过"桥在跑、UDP 队列为 0（说明在消费）、但话题无数据"的情形，
        # 需要用"定时器触发次数 / 状态是否为空"区分"定时器没跑"与"状态为空"。
        self._publish_calls = getattr(self, "_publish_calls", 0) + 1
        if self._publish_calls % 400 == 1:
            self.get_logger().info(
                f"[diag] publish 定时器触发 {self._publish_calls} 次，"
                f"latest 机器人={list(self.latest.keys())}，"
                f"扫描={list(self.latest_scans.keys())}，"
                f"接收错误={getattr(self, '_recv_errors', 0)}")
        self._diag("A 进入 publish，准备取锁")
        # 统一在这里发布 IMU：只有执行器线程会 publish，消除跨线程并发。
        drained = 0
        while self.pending_imu and drained < 64:
            self._publish_fastlio_imu(self.pending_imu.popleft())
            drained += 1
        with self.lock:
            self._diag("B 取到锁")
            state = dict(self.latest)
            state_stamp = float(self.latest_state_stamp)
            images = dict(self.latest_images)
            scans = {name: np.asarray(points, dtype=np.float32).copy()
                     for name, points in self.latest_scans.items()}
            scan_stamps = dict(self.latest_scan_stamp)
            scan_versions = dict(self.scan_version)
            image_versions = dict(self.image_version)
            image_stamps = dict(self.image_stamps)
            state_version = self.state_version
        self._diag("C 释放锁、取完快照")
        state_changed = state_version != self.published_state_version
        now = self.get_clock().now().to_msg()
        # Preserve the simulator's epoch-mapped simulation timestamp.
        # FAST-LIO2 requires IMU and LiDAR to share one monotonic time axis;
        # replacing either with callback-arrival time injects UDP and render
        # scheduling jitter directly into motion propagation.
        state_msg_stamp = (Time(nanoseconds=int(state_stamp * 1e9)).to_msg()
                           if state_stamp > 0.0 else now)
        self._diag("D 进入机器人循环")
        for name, robot in state.items():
            prefix = f"{name}_robot"
            p = robot.get("position", [0, 0, 0.32])
            q = robot.get("orientation", [1, 0, 0, 0])
            world_position = np.asarray(p, dtype=np.float32)
            pose = list(p)
            if name in ROBOTS:
                # Publish odom relative to *this* robot's initial field pose.
                # map->odom above puts this local trajectory back into the
                # official 1:1 field frame.  以前两台车都减 TR 的出生点，
                # BR 的里程计整体偏一个出生区间距。
                start_x, start_y = START_POSE[name]
                pose[0] -= start_x
                pose[1] -= start_y
            tf = TransformStamped()
            if (name != "tr" or not self.external_localization) and state_changed:
                # Stable navigation fallback: the simulator pose provides
                # odom -> base_footprint until live LIO has enough history.
                tf.header.stamp = state_msg_stamp
                tf.header.frame_id = "odom"
                tf.child_frame_id = f"{prefix}/base_footprint"
                tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = pose
                tf.transform.rotation.w, tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z = q
                self.tf.sendTransform(tf)
                if name == "tr":
                    # Nav2 costmap compatibility frame used by the installed
                    # Humble parameters.
                    tf_foot = TransformStamped()
                    tf_foot.header.stamp = state_msg_stamp
                    tf_foot.header.frame_id = "odom"
                    tf_foot.child_frame_id = "base_footprint"
                    tf_foot.transform.translation.x, tf_foot.transform.translation.y, tf_foot.transform.translation.z = pose
                    tf_foot.transform.rotation.w, tf_foot.transform.rotation.x, tf_foot.transform.rotation.y, tf_foot.transform.rotation.z = q
                    self.tf.sendTransform(tf_foot)
                # Nav2 Humble's costmap parameter file currently resolves
                # robot_base_frame to the conventional unprefixed name.
                # Publish this compatibility alias as the same physical pose
                # so the costmaps can activate while the robot TF stays
                # namespaced for sensors and visualization.
                tf_alias = TransformStamped()
                tf_alias.header.stamp = state_msg_stamp
                tf_alias.header.frame_id = "odom"
                tf_alias.child_frame_id = "base_link"
                tf_alias.transform.translation.x, tf_alias.transform.translation.y, tf_alias.transform.translation.z = pose
                tf_alias.transform.rotation.w, tf_alias.transform.rotation.x, tf_alias.transform.rotation.y, tf_alias.transform.rotation.z = q
                self.tf.sendTransform(tf_alias)
            if name == "tr" and not self.logged_state:
                self.get_logger().info(f"sensor state received: tr lidar_points={len(robot.get('scan', []))}")
                self.logged_state = True

            if state_changed and (name != "tr" or not self.external_localization):
                odom = Odometry()
                odom.header.stamp = state_msg_stamp
                # 两台车的里程计都必须在 odom 下，并且各自减去自己的出生点；
                # 旧代码用 TR 的出生点偏移 BR 却把 frame_id 标成 map，与同节点
                # 发布的 odom->base_footprint 自相矛盾，BR 根本无法定位。
                odom.header.frame_id = "odom"
                odom.child_frame_id = f"{prefix}/base_footprint"
                odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = pose
                odom.pose.pose.orientation.w, odom.pose.pose.orientation.x, odom.pose.pose.orientation.y, odom.pose.pose.orientation.z = q
                self.pubs[name]["odom"].publish(odom)
                self.pubs[name]["odometry"].publish(odom)

            if state_changed and self.pubs[name]["ground_truth"] is not None:
                truth = Odometry()
                truth.header.stamp = state_msg_stamp
                truth.header.frame_id = "map"
                truth.child_frame_id = f"{prefix}/base_footprint_ground_truth"
                truth.pose.pose.position.x = float(world_position[0])
                truth.pose.pose.position.y = float(world_position[1])
                truth.pose.pose.position.z = float(world_position[2])
                truth.pose.pose.orientation.w = float(q[0])
                truth.pose.pose.orientation.x = float(q[1])
                truth.pose.pose.orientation.y = float(q[2])
                truth.pose.pose.orientation.z = float(q[3])
                # Mark this as deterministic simulator truth while retaining
                # a valid covariance matrix for plotting/evaluation tools.
                truth.pose.covariance[0] = 1.0e-9
                truth.pose.covariance[7] = 1.0e-9
                truth.pose.covariance[14] = 1.0e-9
                truth.pose.covariance[21] = 1.0e-9
                truth.pose.covariance[28] = 1.0e-9
                truth.pose.covariance[35] = 1.0e-9
                self.pubs[name]["ground_truth"].publish(truth)

            if state_changed:
                joint_state = JointState()
                joint_state.header.stamp = state_msg_stamp
                joint_state.name = [
                    f"{prefix}/lf0_Joint",
                    f"{prefix}/lf1_Joint",
                    f"{prefix}/l_wheel_Joint",
                    f"{prefix}/rf0_Joint",
                    f"{prefix}/rf1_Joint",
                    f"{prefix}/r_wheel_Joint",
                ]
                joint_state.position = [float(value) for value in robot.get("joints", [])]
                joint_state.velocity = [
                    float(value) for value in robot.get("joint_velocities", [])
                ]
                self.pubs[name]["joint_states"].publish(joint_state)

                diagnostics = Float32MultiArray()
                diagnostics.layout.dim = [MultiArrayDimension(
                    label=(
                        "raw_action[6],filtered_action[6],control_action[6],"
                        "virtual_leg_angle[2],virtual_leg_angle_rate[2],"
                        "virtual_leg_angle_rate_filtered[2],"
                        "rl_authority[1],terrain_relief_m[1],"
                        "requested_command[3],applied_command[3],"
                        "body_angular_velocity[3],body_linear_velocity[3],"
                        "safe_control_debug[8],ramp_entry_debug[2]"
                    ),
                    size=48,
                    stride=48,
                )]
                diagnostics.data = [float(value) for key in (
                    "policy_action_raw",
                    "policy_action_filtered",
                    "control_action",
                    "virtual_leg_angle",
                    "virtual_leg_angle_rate",
                    "virtual_leg_angle_rate_filtered",
                ) for value in robot.get(key, [])]
                diagnostics.data.extend((
                    float(robot.get("rl_authority", 0.0)),
                    float(robot.get("terrain_relief", 0.0)),
                ))
                diagnostics.data.extend(
                    float(value) for value in robot.get(
                        "requested_command", (0.0, 0.0, 0.0)
                    )
                )
                diagnostics.data.extend(
                    float(value) for value in robot.get(
                        "applied_command", (0.0, 0.0, 0.0)
                    )
                )
                diagnostics.data.extend(
                    float(value) for value in robot.get(
                        "body_angular_velocity", (0.0, 0.0, 0.0)
                    )
                )
                diagnostics.data.extend(
                    float(value) for value in robot.get(
                        "body_linear_velocity", (0.0, 0.0, 0.0)
                    )
                )
                diagnostics.data.extend(
                    float(value) for value in robot.get(
                        "safe_control_debug", (0.0,) * 8
                    )
                )
                diagnostics.data.extend(
                    float(value) for value in robot.get(
                        "ramp_entry_debug", (0.0, 0.0)
                    )
                )
                self.pubs[name]["controller_diagnostics"].publish(diagnostics)

            if scan_versions.get(name, 0) != self.published_scan_version[name]:
                scan = LaserScan()
                scan_stamp = (Time(nanoseconds=int(scan_stamps.get(name, state_stamp) * 1e9)).to_msg()
                              if scan_stamps.get(name, state_stamp) > 0.0 else now)
                scan.header.stamp, scan.header.frame_id = scan_stamp, f"{prefix}/lidar"
                scan.angle_min, scan.angle_max = -np.pi, np.pi
                scan.angle_increment = 2 * np.pi / 360
                scan.range_min, scan.range_max = 0.05, 30.0
                cloud = scans.get(name, np.empty((0, 6), dtype=np.float32))
                pts = cloud[:, :3]
                # **必须向量化**。原先这里是逐点 Python 循环：
                #   for x, y, _ in pts: angle=atan2(...); ranges[index]=min(...)
                # 每帧 11468 个点，10 Hz 就是每秒 11 万次 Python 级 atan2/hypot，
                # 单线程执行器会被彻底占满，导致 0.005 s 的 publish 定时器
                # "触发几次后永久停摆"（实测正是如此，且进程仍活、UDP 仍被消费，
                # 极具迷惑性）。改成 numpy 后同样逻辑只需一次向量运算。
                if len(pts):
                    xy = np.asarray(pts[:, :2], dtype=np.float64)
                    angles = np.arctan2(xy[:, 1], xy[:, 0])
                    bins = (((angles + np.pi) / (2.0 * np.pi) * 360.0).astype(np.int64)) % 360
                    dist = np.hypot(xy[:, 0], xy[:, 1])
                    ranges_arr = np.full(360, np.inf, dtype=np.float64)
                    np.minimum.at(ranges_arr, bins, dist)
                    scan.ranges = [float(value) for value in ranges_arr]
                else:
                    scan.ranges = [float("inf")] * 360
                if self.pubs[name]["scan"] is not None:
                    self.pubs[name]["scan"].publish(scan)
                if self.pubs[name]["points"] is not None:
                    # `/points` is the visualization / 3-D planner cloud.
                    # Publish it directly in map coordinates so it overlays
                    # FAST-LIO's registered cloud without relying on a second
                    # asynchronous TF chain.  The Livox topic below remains
                    # in the real lidar frame for FAST-LIO input.
                    if name == "tr" and len(pts):
                        # Native MuJoCo-LiDAR returns points in the sensor's
                        # local axes. Apply the complete body quaternion,
                        # not only yaw; omitting roll/pitch produces the
                        # slanted cloud seen when the Go2 is tilted.
                        rotation = quat_wxyz_to_rotmat(q)
                        offset = np.asarray(robot.get("lidar_offset", [0.22, 0.0, 0.36]), dtype=np.float32)
                        local_from_base = pts + offset
                        map_pts = world_position + local_from_base @ rotation.T
                        self.pubs[name]["points"].publish(pointcloud(map_pts, scan_stamp, "map"))
                    else:
                        self.pubs[name]["points"].publish(pointcloud(pts, scan_stamp, f"{prefix}/lidar"))
                if self.pubs[name]["livox"] is not None:
                    livox_msg = livox_cloud(cloud, scan_stamp, f"{prefix}/lidar")
                    # Do not feed the initial UDP handshake frame (point_num=0)
                    # into FAST-LIO.  The PB2025 filter treats it as a real
                    # scan, which leaves an empty packet at the head of its
                    # time queue and prevents the first valid scan from being
                    # synchronized with IMU data.
                    if livox_msg.point_num > 0:
                        self.pubs[name]["livox"].publish(livox_msg)
                    if name == "tr" and livox_msg.point_num > 0 and not getattr(self, "logged_livox", False):
                        first = livox_msg.points[0] if livox_msg.points else None
                        self.get_logger().info(
                            "Livox CustomMsg active: point_num=%d frame=%s timebase=%d first=(%.3f,%.3f,%.3f) line=%d tag=%d" % (
                                livox_msg.point_num, livox_msg.header.frame_id,
                                livox_msg.timebase,
                                first.x if first else 0.0,
                                first.y if first else 0.0,
                                first.z if first else 0.0,
                                first.line if first else -1,
                                first.tag if first else -1))
                        self.logged_livox = True
                if self.pubs[name]["velodyne"] is not None and len(cloud):
                    velodyne_msg = velodyne_cloud(cloud, scan_stamp, f"{prefix}/lidar")
                    self.pubs[name]["velodyne"].publish(velodyne_msg)
                    if name == "tr" and not getattr(self, "logged_velodyne", False):
                        self.get_logger().info(
                            f"PB2025 Velodyne PointXYZIRT active: {velodyne_msg.width} points, "
                            f"32 rings on /{prefix}/velodyne_points")
                        self.logged_velodyne = True
                if len(pts) > 0 and not self.logged_scan:
                    self.get_logger().info(
                        f"LiDAR PointCloud2 active: {len(pts)} points on {prefix}/points"
                    )
                    self.logged_scan = True
                self.published_scan_version[name] = scan_versions[name]
                # 调试宽视场点云：与正式点云同一帧号体系，但独立版本号，
                # 只有变化时才发，避免 10 Hz 空转。
                wide_pub = self.pubs[name].get("debug_scan")
                if wide_pub is not None:
                    with self.lock:
                        wide = self.latest_wide.get(name)
                        wide_ver = self.wide_version.get(name, 0)
                        wide_stamp = self.wide_stamps.get(name, 0.0)
                    if wide is not None and len(wide) and wide_ver != self.published_wide_version[name]:
                        wide_ns = int(wide_stamp * 1e9)
                        debug_msg = PointCloud2()
                        debug_msg.header.stamp = (Time(nanoseconds=wide_ns).to_msg()
                                                  if wide_ns > 0 else scan_stamp)
                        debug_msg.header.frame_id = f"{prefix}/lidar"
                        debug_msg.height = 1
                        debug_msg.width = int(len(wide))
                        debug_msg.fields = [PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
                                            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
                                            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1)]
                        debug_msg.is_bigendian = False
                        debug_msg.point_step = 12
                        debug_msg.row_step = debug_msg.point_step * debug_msg.width
                        debug_msg.is_dense = False
                        debug_msg.data = np.ascontiguousarray(
                            wide[:, :3], dtype=np.float32).tobytes()
                        wide_pub.publish(debug_msg)
                        self.published_wide_version[name] = wide_ver

            encoded = images.get(name, "")
            if encoded and image_versions.get(name, 0) != self.published_image_version[name]:
                with PILImage.open(io.BytesIO(base64.b64decode(encoded))) as decoded:
                    image = np.asarray(decoded.convert("RGB"))
                if image.size:
                    msg = Image()
                    # 用渲染时刻而不是发布时刻：否则图像与雷达/里程计差 0~50 ms
                    # 随机偏移，任何视觉-激光融合都会在这里错位。
                    stamp_ns = int(image_stamps.get(name, 0.0) * 1e9)
                    msg.header.stamp = (Time(nanoseconds=stamp_ns).to_msg()
                                        if stamp_ns > 0 else now)
                    msg.header.frame_id = f"{prefix}/camera_link"
                    msg.height, msg.width = image.shape[:2]
                    msg.encoding, msg.step = "rgb8", image.shape[1] * 3
                    msg.data = image.tobytes()
                    if self.pubs[name]["image"] is not None:
                        self.pubs[name]["image"].publish(msg)
                    info = CameraInfo()
                    info.header = msg.header
                    info.width, info.height = msg.width, msg.height
                    info.distortion_model = "plumb_bob"
                    # 内参必须由相机 fovy 解析式给，不能拍脑袋写 width*0.9：
                    # 480x360 / fovy=60 的真值是 fx=fy=311.77，旧值 432 偏大 38.6%，
                    # 会把所有深度估计缩短约 28%。D/R/P 以前全是 0（R 应为单位阵），
                    # image_geometry 与 solvePnP 拿到会直接算错。
                    forward = 0.5 * msg.height / math.tan(
                        math.radians(self.camera_fovy_deg) * 0.5)
                    cx = (msg.width - 1) / 2.0
                    cy = (msg.height - 1) / 2.0
                    info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
                    info.k = [forward, 0.0, cx, 0.0, forward, cy, 0.0, 0.0, 1.0]
                    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                    info.p = [forward, 0.0, cx, 0.0, 0.0, forward, cy, 0.0,
                              0.0, 0.0, 1.0, 0.0]
                    if self.pubs[name]["info"] is not None:
                        self.pubs[name]["info"].publish(info)
                    self.published_image_version[name] = image_versions[name]

            publish_interpolated_imu = name == "tr" and self.external_localization
            if state_changed or publish_interpolated_imu:
                imu = Imu()
                # Dense LiDAR frames are chunked over localhost UDP and can
                # coalesce simulator state packets.  Z-LIO still needs a
                # regular IMU clock between those measured states.  Hold the
                # latest physical sample and timestamp it at this 200 Hz ROS
                # timer; no simulator pose or velocity truth is injected.
                imu.header.stamp = now if publish_interpolated_imu else state_msg_stamp
                imu.header.frame_id = f"{prefix}/imu"
                imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = q
                av = robot.get("angular_velocity", [0.0, 0.0, 0.0])
                acc = robot.get("linear_acceleration", [0.0, 0.0, 9.81])
                imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = av
                imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = acc
                imu.orientation_covariance[0] = 0.01
                imu.angular_velocity_covariance[0] = 0.01
                imu.linear_acceleration_covariance[0] = 0.05
                self.pubs[name]["imu"].publish(imu)
        if state_changed:
            self.published_state_version = state_version


def main():
    rclpy.init()
    node = MujocoRosBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
