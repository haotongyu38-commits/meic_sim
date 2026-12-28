from array import array
from collections import deque
from functools import partial
import json
from math import isfinite
from time import monotonic

import cv2
from cv_bridge import CvBridge, CvBridgeError
from meic_livo_msgs.msg import Bev
import numpy as np
import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .grid import Grid, cloud_xyz, rotation, visible_points
from .project import rectilinear_pixels
from .sensor_stats import SensorStats
from .timing import latest_at, rgb_candidate, seconds


def transform_parts(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    translation = np.array([t.x, t.y, t.z])
    if not np.isfinite(translation).all():
        raise ValueError("Invalid TF translation")
    return rotation(np.array([q.x, q.y, q.z, q.w])), translation



class Mapper(Node):
    def __init__(self):
        super().__init__("mapper")
        defaults = {
            "cloud_topic": "/cloud_registered", "rgb_topic": "/camera/front/color/image_raw",
            "camera_info_topic": "/camera/front/color/camera_info",
            "depth_topic": "/camera/front/aligned_depth_to_color/image_raw",
            "map_frame": "map", "base_frame": "base_link", "x_min": -5.6, "y_min": -5.6,
            "rows": 224, "cols": 224, "resolution": 0.05,
            "z_edges": [0.04, 0.20, 0.35, 0.70, 1.05, 1.45, 2.10],
            "geometry_ttl_s": 8.0, "color_ttl_s": 4.0, "rgb_slop_s": 0.025, "rgb_pair_wait_s": 0.04,
            "rgb_time_offset_s": 0.0,
            "depth_slop_s": 0.020, "depth_clear_hz": 5.0, "depth_gate_m": 0.12, "require_depth": False,
            "cloud_tf_wait_s": 0.2, "max_pose_age_s": 0.25, "max_points": 24000,
            "publish_hz": 10.0, "process_hz": 120.0,
        }
        self.p = {name: self.declare_parameter(name, value).value for name, value in defaults.items()}
        self.grid = Grid(**{key: self.p[key] for key in (
            "x_min", "y_min", "rows", "cols", "resolution", "z_edges",
            "geometry_ttl_s", "color_ttl_s")})
        if (not all(isfinite(self.p[key]) and self.p[key] > 0 for key in (
                "max_points", "publish_hz", "rgb_slop_s", "depth_gate_m", "cloud_tf_wait_s",
                "max_pose_age_s", "depth_slop_s", "process_hz"))
                or not isfinite(self.p["rgb_time_offset_s"])
                or not 0 <= self.p["rgb_pair_wait_s"] < self.p["cloud_tf_wait_s"]
                or not 0 <= self.p["depth_clear_hz"] < float("inf")):
            raise ValueError("Mapper timing, projection and point limits must be positive")
        self.bridge = CvBridge()
        self.tf = Buffer(cache_time=Duration(seconds=5), node=self)
        self.listener = TransformListener(self.tf, self)
        self.rgb, self.depth, self.info = deque(maxlen=12), deque(maxlen=12), deque(maxlen=30)
        self.clouds = deque(maxlen=8)
        self.color_jobs = deque(maxlen=8)
        self.last_cloud = None
        self.last_clear = -float("inf")
        self.images = {}
        self.stats = SensorStats()
        self.clock_jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                          on_clock_change=True), post_callback=self.reset)
        for kind, topic, callback in (
            (PointCloud2, "cloud_topic", partial(self.buffer_input, "cloud", self.clouds)),
            (Image, "rgb_topic", partial(self.buffer_input, "rgb", self.rgb)),
            (Image, "depth_topic", partial(self.buffer_input, "depth", self.depth)),
            (CameraInfo, "camera_info_topic", self.info.append),
        ):
            if self.p[topic]:
                self.create_subscription(kind, self.p[topic], callback, qos_profile_sensor_data)
        self.bev_pub = self.create_publisher(Bev, "/meic/bev", 2)
        self.preview = self.create_publisher(Image, "/meic/bev_preview", 2)
        self.projection = self.create_publisher(Image, "/meic/front_projection", 2)
        self.telemetry = self.create_publisher(String, "/meic/fusion_stats", 5)
        self.create_timer(1 / self.p["process_hz"], self.process)
        self.create_timer(1 / self.p["publish_hz"], self.publish)
        self.create_timer(1.0, self.publish_stats)

    def buffer_input(self, key, queue, msg):
        self.stats.count(key)
        if key == "cloud" and len(queue) == queue.maxlen:
            self.stats.count("cloud_queue_drop")
        queue.append(msg)

    def publish_stats(self):
        self.telemetry.publish(String(data=json.dumps(self.stats.report())))
        self.stats = SensorStats()

    def decoded(self, key, msg, encoding):
        cached, image = self.images.get(key, (None, None))
        if cached is not msg:
            image = self.bridge.imgmsg_to_cv2(msg, encoding)
            if key == "depth":
                if msg.encoding == "16UC1":
                    image = image.astype(np.float32) / 1000
                else:
                    image = np.where(np.isfinite(image) & (image > 0), image, 0)
            self.images[key] = msg, image
        return image

    def reset(self, _jump):
        self.grid.reset()
        self.tf.clear()
        for queue in (self.clouds, self.rgb, self.depth, self.info, self.color_jobs):
            queue.clear()
        self.last_cloud = None
        self.last_clear = -float("inf")
        self.images.clear()
        self.stats = SensorStats()

    def process(self):
        now = self.get_clock().now().nanoseconds / 1e9
        self.process_cloud(now)
        self.process_color(now)

    def process_cloud(self, now):
        if not self.clouds:
            return
        msg = self.clouds[0]
        stamp = seconds(msg.header.stamp)
        if (stamp <= 0 or not msg.header.frame_id or now - stamp > 0.75
                or stamp - now > self.p["cloud_tf_wait_s"]
                or (self.last_cloud and stamp <= seconds(self.last_cloud))):
            self.clouds.popleft()
            self.stats.count("invalid_cloud")
            return
        if stamp > now:
            return
        try:
            if msg.header.frame_id == self.p["map_frame"]:
                r, t = np.eye(3), np.zeros(3)
            else:
                r, t = transform_parts(self.tf.lookup_transform(
                    self.p["map_frame"], msg.header.frame_id, Time.from_msg(msg.header.stamp)))
        except (TransformException, ValueError) as error:
            if now - stamp >= self.p["cloud_tf_wait_s"]:
                self.get_logger().warn(f"Cloud TF: {error}", throttle_duration_sec=2.0)
                self.stats.count("cloud_tf")
                self.clouds.popleft()
            return
        self.clouds.popleft()
        try:
            xyz = cloud_xyz(msg, self.p["max_points"]) @ r.T + t
            inside, cells = self.grid.cells_for(xyz)
        except (ValueError, KeyError, TypeError, OverflowError) as error:
            self.get_logger().warn(f"PointCloud2 rejected: {error}", throttle_duration_sec=2.0)
            self.stats.count("invalid_cloud")
            return
        if not len(xyz):
            self.stats.count("invalid_cloud")
            return
        self.grid.hit(cells, stamp)
        self.last_cloud = msg.header.stamp
        self.stats.count("mapped")
        if self.p["rgb_topic"]:
            if len(self.color_jobs) == self.color_jobs.maxlen:
                self.stats.count("pair_queue_drop")
            self.color_jobs.append((stamp, xyz, inside, cells))

    def process_color(self, now):
        if not self.color_jobs:
            return
        stamp, xyz, inside, cells = self.color_jobs[0]
        expired = now - stamp >= self.p["cloud_tf_wait_s"]
        offset = self.p["rgb_time_offset_s"]
        img = rgb_candidate(self.rgb, stamp, now, self.p["rgb_slop_s"],
                            self.p["rgb_pair_wait_s"], offset)
        if img is None:
            if expired:
                self.stats.count("no_rgb")
                self.color_jobs.popleft()
            return
        started = monotonic()
        try:
            colored = self.fuse_color(img, xyz, inside, cells, now, expired)
        except TransformException as error:
            if expired:
                self.stats.count("camera_tf")
                self.get_logger().warn(f"RGB-D TF: {error}", throttle_duration_sec=2.0)
                self.color_jobs.popleft()
            return
        except (ValueError, CvBridgeError, cv2.error) as error:
            self.stats.count("projection_error")
            self.get_logger().warn(f"RGB-D projection skipped: {error}", throttle_duration_sec=2.0)
            self.color_jobs.popleft()
            return
        if colored is not None:
            skew = seconds(img.header.stamp) + offset - stamp
            self.stats.paired(skew, now - stamp, monotonic() - started, colored)
            self.color_jobs.popleft()
        elif expired:
            self.stats.count("projection_error")
            self.color_jobs.popleft()

    def camera_projector(self, img, header_stamp, info, rgb):
        height, width = rgb.shape[:2]
        if (info.height, info.width) != (height, width):
            raise ValueError("Image size differs from CameraInfo")
        time = Time.from_msg(header_stamp) + Duration(seconds=self.p["rgb_time_offset_s"])
        r, t = transform_parts(self.tf.lookup_transform(
            img.header.frame_id, self.p["map_frame"], time))
        return partial(self.project, r=r, t=t, width=width, height=height,
                       k=np.asarray(info.k).reshape(3, 3), d=np.asarray(info.d))

    def fuse_color(self, img, xyz, inside, cells, now, expired):
        raw_stamp = seconds(img.header.stamp)
        stamp = raw_stamp + self.p["rgb_time_offset_s"]
        info = latest_at(self.info, raw_stamp, 1.0, frame=img.header.frame_id, allow_static=True)
        if info is None:
            return None
        if info.distortion_model not in ("", "plumb_bob", "rational_polynomial") or info.k[0] <= 0:
            raise ValueError("Unsupported RGB intrinsics")
        rgb = self.decoded("rgb", img, "rgb8")
        project = self.camera_projector(img, img.header.stamp, info, rgb)
        depth, depth_header_stamp = self.aligned_depth(img, raw_stamp, now)
        if depth is None and (self.p["require_depth"] or (self.p["depth_topic"] and not expired)):
            return None

        gate = self.p["depth_gate_m"]
        index, u, v, z = project(xyz)
        visible = visible_points(u, v, z, rgb.shape[:2], gate)
        if depth is not None:
            depth_stamp = seconds(depth_header_stamp) + self.p["rgb_time_offset_s"]
            same_exposure = depth_header_stamp == img.header.stamp
            depth_project = (project if same_exposure
                             else self.camera_projector(img, depth_header_stamp, info, rgb))
            if same_exposure:
                measured = depth[v, u]
                compatible = np.abs(measured - z) <= gate
                if not self.p["require_depth"]:
                    compatible |= measured <= 0
            else:
                di, du, dv, dz = depth_project(xyz[index])
                measured = depth[dv, du]
                compatible = np.full(len(index), not self.p["require_depth"], dtype=bool)
                compatible[di] = np.abs(measured - dz) <= gate
                if not self.p["require_depth"]:
                    compatible[di] |= measured <= 0
            visible &= compatible
            clear_hz = self.p["depth_clear_hz"]
            if clear_hz and depth_stamp - self.last_clear >= 1 / clear_hz:
                self.grid.clear_visible(depth_stamp, depth_project, lambda x, y: depth[y, x], gate)
                self.last_clear = depth_stamp

        keep = inside[index] & visible
        cell_for_point = np.zeros(len(xyz), dtype=np.intp)
        cell_for_point[inside] = cells
        self.grid.paint(cell_for_point[index[keep]], rgb[v[keep], u[keep]], stamp)
        if self.projection.get_subscription_count():
            overlay = rgb.copy()
            overlay[v[~visible], u[~visible]] = (255, 174, 75)
            overlay[v[visible], u[visible]] = (0, 255, 255)
            message = self.bridge.cv2_to_imgmsg(overlay, "rgb8")
            message.header = img.header
            self.projection.publish(message)
            self.stats.count("projection")
        return bool(keep.any())

    def aligned_depth(self, img, raw_stamp, now):
        offset = self.p["rgb_time_offset_s"]
        candidates = [item for item in self.depth if item.header.frame_id == img.header.frame_id
                      and 0 < seconds(item.header.stamp)
                      and 0 < seconds(item.header.stamp) + offset <= now
                      and abs(seconds(item.header.stamp) - raw_stamp) <= self.p["depth_slop_s"]
                      and (item.width, item.height) == (img.width, img.height)
                      and item.encoding in ("16UC1", "32FC1")]
        if not candidates:
            return None, None
        item = min(candidates, key=lambda d: abs(seconds(d.header.stamp) - raw_stamp))
        return self.decoded("depth", item, "passthrough"), item.header.stamp

    @staticmethod
    def project(xyz, r, t, width, height, k, d):
        camera = xyz @ r.T + t
        index = np.flatnonzero(camera[:, 2] > 0.10)
        if not len(index):
            return index, index, index, np.array([])
        if d.size in (0, 4, 5, 8):
            u, v = rectilinear_pixels(camera[index], k, d)
        else:
            uv, _ = cv2.projectPoints(camera[index], np.zeros(3), np.zeros(3), k, d)
            u, v = uv.reshape(-1, 2).T
        valid = (u >= 0) & (u < width - 0.5) & (v >= 0) & (v < height - 0.5)
        index = index[valid]
        return index, np.rint(u[valid]).astype(int), np.rint(v[valid]).astype(int), camera[index, 2]

    def publish(self):
        if self.last_cloud is None:
            return
        now = self.get_clock().now()
        stamp = now.nanoseconds / 1e9
        if stamp < seconds(self.last_cloud):
            return
        cells = self.grid.render(stamp)
        result = Bev()
        result.header.stamp, result.header.frame_id = now.to_msg(), self.p["map_frame"]
        result.cloud_stamp, result.grid_id = self.last_cloud, self.grid.id
        result.layers, result.rows, result.cols = self.grid.shape
        result.cells = array("B", cells.tobytes())
        try:
            tf = self.tf.lookup_transform(self.p["map_frame"], self.p["base_frame"], Time())
            r, t = transform_parts(tf)
            result.pose_valid = bool(0 <= stamp - seconds(tf.header.stamp) <= self.p["max_pose_age_s"])
            result.x, result.y = float(t[0]), float(t[1])
            result.yaw = float(np.arctan2(r[1, 0], r[0, 0]))
        except (TransformException, ValueError):
            pass
        self.bev_pub.publish(result)
        self.stats.count("bev")
        if not self.preview.get_subscription_count():
            return
        rgb = cells[..., :3].copy()
        rgb[(cells[..., 3] > 0) & (cells[..., 4] == 0)] = (75, 75, 75)
        preview = self.bridge.cv2_to_imgmsg(np.ascontiguousarray(
            np.concatenate(rgb[:, ::-1, :, :], axis=1)), "rgb8")
        preview.header = result.header
        self.preview.publish(preview)


def main():
    rclpy.init()
    node = Mapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
