from collections import deque
import math

from geometry_msgs.msg import TransformStamped
from meic_livo_msgs.srv import CalibrateField
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener
import yaml

from .calibration import field_transform, stable_pose
from .grid import rotation
from .policy import Field
from .timing import seconds


class ManualFieldTf(Node):
    def __init__(self):
        super().__init__("manual_tf")
        defaults = {
            "field": "", "odom_frame": "camera_init", "base_frame": "base_link",
            "stable_window_s": 0.6, "max_pose_age_s": 0.3,
            "max_motion_m": 0.025, "max_yaw_rad": 0.05,
        }
        self.p = {key: self.declare_parameter(key, value).value for key, value in defaults.items()}
        self.field = Field(self.p["field"])
        self.odom = self.p["odom_frame"]
        self.base = self.p["base_frame"]
        if not self.field.anchors:
            raise ValueError("Define anchors in the field file before enabling manual_tf")
        if len({self.odom, self.base, self.field.frame}) != 3 or not self.odom or not self.base:
            raise ValueError("The map, odometry and base frames must be distinct")
        if not all(math.isfinite(self.p[key]) and self.p[key] > 0 for key in (
                "stable_window_s", "max_pose_age_s", "max_motion_m", "max_yaw_rad")):
            raise ValueError("Invalid manual calibration stability parameters")
        if self.get_parameter("use_sim_time").value:
            raise ValueError("For bag replay use the originally recorded /tf_static")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = StaticTransformBroadcaster(self)
        self.poses = deque()
        self.current_anchor = None
        self.create_timer(0.05, self.sample)
        self.create_service(CalibrateField, "/meic/calibrate_field", self.calibrate)
        self.get_logger().info(f"Waiting for an anchor: {', '.join(sorted(self.field.anchors))}")

    def sample(self):
        if self.current_anchor is not None:
            return
        try:
            tf = self.buffer.lookup_transform(self.odom, self.base, Time())
            stamp = seconds(tf.header.stamp)
            t, q = tf.transform.translation, tf.transform.rotation
            r = rotation([q.x, q.y, q.z, q.w])
        except (TransformException, ValueError):
            self.poses.clear()
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if stamp <= 0 or not 0 <= now - stamp <= self.p["max_pose_age_s"]:
            self.poses.clear()
            return
        pose = t.x, t.y, t.z, math.atan2(r[1, 0], r[0, 0])
        if not all(map(math.isfinite, pose)):
            self.poses.clear()
            return
        if self.poses and stamp < self.poses[-1][0]:
            self.poses.clear()
        if self.poses and stamp == self.poses[-1][0]:
            return
        self.poses.append((stamp, pose))
        cutoff = stamp - self.p["stable_window_s"]
        while len(self.poses) > 2 and self.poses[1][0] <= cutoff:
            self.poses.popleft()

    def calibrate(self, request, response):
        anchor = request.anchor
        if self.current_anchor is not None:
            response.message = f"Field already locked at {self.current_anchor}. Restart the session to re-anchor."
            return response
        if anchor not in self.field.anchors:
            response.message = f"Unknown anchor. Available: {', '.join(sorted(self.field.anchors))}"
            return response
        frames = yaml.safe_load(self.buffer.all_frames_as_yaml()) or {}
        parent = frames.get(self.odom, {}).get("parent")
        if parent or self.buffer.can_transform(self.field.frame, self.odom, Time()):
            response.message = f"{self.odom} already has a TF reference. Stop the other map TF publisher."
            return response

        now = self.get_clock().now()
        pose = stable_pose(self.poses, now.nanoseconds / 1e9, self.p["stable_window_s"],
                           self.p["max_pose_age_s"], self.p["max_motion_m"], self.p["max_yaw_rad"])
        if pose is None:
            response.message = f"Need a fresh, stable {self.odom} -> {self.base} TF. Stop BR and retry."
            return response

        x, y, z, yaw = field_transform(self.field.anchors[anchor], pose)
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id = now.to_msg(), self.field.frame
        tf.child_frame_id = self.odom
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = x, y, z
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.broadcaster.sendTransform(tf)
        self.current_anchor = anchor
        response.success = True
        response.message = (f"{anchor}: {self.field.frame} -> {self.odom}, "
                            f"translation=({x:.3f}, {y:.3f}, {z:.3f}) m, yaw={yaw:.3f} rad")
        self.get_logger().info(response.message)
        return response


def main():
    rclpy.init()
    node = ManualFieldTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
