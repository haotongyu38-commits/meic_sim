from collections import deque
import json
import math
import os
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
from meic_livo_msgs.msg import Bev, RobotState
from meic_livo_msgs.srv import CalibrateField
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .debug_render import AMBER, BUTTONS, GREEN, MUTED, SIZE, MapSpec, render_dashboard
from .policy import Field, tensor
from .timing import seconds


WINDOW = "MEIC BR Debug"
KEYS = {ord(key): action for key, action in {
    "[": "lower", "]": "higher", "a": "layer", "s": "capture",
    "k": "anchor", "c": "calibrate", "m": "match", "q": "quit",
}.items()}


def paired_rgb(frames, overlay):
    if overlay is not None:
        for frame in reversed(frames):
            a, b = frame.header, overlay.header
            if (a.frame_id == b.frame_id and a.stamp.sec == b.stamp.sec
                    and a.stamp.nanosec == b.stamp.nanosec):
                return frame, True
    return (frames[-1] if frames else None), False


class DebugView(Node):
    def __init__(self):
        super().__init__("debug_view")
        defaults = {
            "field": "", "rgb_topic": "/camera/front/color/image_raw", "map_frame": "map",
            "x_min": -5.6, "y_min": -5.6, "resolution": 0.05,
            "z_edges": [0.04, 0.20, 0.35, 0.70, 1.05, 1.45, 2.10],
            "allow_capture": False, "allow_calibration": False, "viewer_hz": 30.0,
        }
        p = {key: self.declare_parameter(key, value).value for key, value in defaults.items()}
        self.spec = MapSpec(p["x_min"], p["y_min"], p["resolution"], tuple(p["z_edges"]))
        if not all(map(math.isfinite, (self.spec.x_min, self.spec.y_min, self.spec.resolution))) or self.spec.resolution <= 0:
            raise ValueError("Invalid map origin or resolution")
        if not 1 <= p["viewer_hz"] <= 60:
            raise ValueError("viewer_hz must be between 1 and 60")
        self.period = 1 / p["viewer_hz"]
        self.map_frame = p["map_frame"]
        self.bridge = CvBridge()
        field = Field(p["field"])
        self.targets = {label.split(":", 1)[1]: field.targets[index]
                        for label, (_, index) in field.options.items() if index}
        self.anchors = sorted(field.anchors) if p["allow_calibration"] else []
        self.anchor_index = 0
        self.anchor_locked = False
        self.capture_allowed = p["allow_capture"]

        self.rgb_frames = deque(maxlen=16)
        self.projection = None
        self.match_rgb = False
        self.sensor_stats = {}
        self.images = {}
        self.bev = self.cells = self.state = None
        self.received = {}
        self.layer = -1
        self.decision = ""
        self.message = "M compares frames at the same exposure. Q closes the viewer."
        self.running = True

        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if p["rgb_topic"]:
            self.create_subscription(Image, p["rgb_topic"], self.on_rgb, sensor)
        self.create_subscription(Image, "/meic/front_projection", self.on_projection, sensor)
        self.create_subscription(Bev, "/meic/bev", self.on_bev, sensor)
        self.create_subscription(String, "/meic/decision", self.on_decision, sensor)
        self.create_subscription(String, "/meic/fusion_stats", self.on_stats, sensor)
        self.create_subscription(RobotState, "/meic/robot_state", self.on_state, sensor)
        self.capture_client = self.create_client(Trigger, "/meic/capture_sample")
        self.calibration_client = self.create_client(CalibrateField, "/meic/calibrate_field")
        self.request = None
        self.request_started = 0.0

    def on_rgb(self, msg):
        self.rgb_frames.append(msg)
        self.received["RGB"] = time.monotonic()

    def on_projection(self, msg):
        self.projection = msg
        self.received["PROJECT"] = time.monotonic()

    def on_bev(self, msg):
        try:
            if msg.header.frame_id != self.map_frame:
                raise ValueError(f"Expected map frame {self.map_frame}, got {msg.header.frame_id}")
            if min(msg.layers, msg.rows, msg.cols) <= 0:
                raise ValueError("Invalid BEV dimensions")
            cells = tensor(msg)
        except ValueError as error:
            self.bev = self.cells = None
            self.get_logger().warn(str(error), throttle_duration_sec=2.0)
            return
        self.bev, self.cells = msg, cells
        self.received["MAP"] = time.monotonic()
        if self.layer >= self.cells.shape[0]:
            self.layer = -1

    def on_state(self, msg):
        self.state = msg
        self.received["BR"] = time.monotonic()

    def on_decision(self, msg):
        self.decision = msg.data
        self.received["POLICY"] = time.monotonic()

    def on_stats(self, msg):
        try:
            stats = json.loads(msg.data)
            if isinstance(stats, dict) and isinstance(stats.get("hz"), dict):
                self.sensor_stats = stats
                self.received["stats"] = time.monotonic()
        except ValueError:
            pass

    def frame(self, name, msg):
        if msg is None:
            return None
        saved, rendered = self.images.get(name, (None, None))
        if saved is not msg:
            try:
                rendered = self.bridge.imgmsg_to_cv2(msg, "rgb8")
            except CvBridgeError as error:
                self.get_logger().warn(f"{name} conversion: {error}", throttle_duration_sec=2.0)
                rendered = None
            self.images[name] = (msg, rendered)
        return rendered

    def fresh(self, name, now):
        return name in self.received and now - self.received[name] < 0.9

    def status(self, name, now):
        if name not in self.received:
            return name, "WAIT", MUTED
        if not self.fresh(name, now):
            return name, "STALE", AMBER
        hz = self.sensor_stats.get("hz", {})
        rate = hz.get({"RGB": "rgb", "PROJECT": "projection"}.get(name))
        if now - self.received.get("stats", -math.inf) < 2.5 and isinstance(rate, (int, float)):
            return name, f"{rate:.1f} Hz", GREEN
        return name, "LIVE", GREEN

    def render(self, now):
        if self.request is not None and not self.request.done() and now - self.request_started > 5:
            pending, self.request = self.request, None
            pending.cancel()
            self.message = "Service response timed out. Check the terminal before retrying."
        matched_frame, paired = paired_rgb(
            self.rgb_frames, self.projection if self.match_rgb and self.fresh("PROJECT", now) else None,
        )
        rgb_details = ("Paired to projection time [M]" if paired else
                       "No matching exposure [M]" if self.match_rgb else "Live RGB [M to compare exposures]")
        raw = self.frame("RGB", matched_frame if paired or not self.match_rgb else None)
        projection = self.frame("PROJECT", self.projection)
        pose = None
        cloud = ("MID360", "WAIT", MUTED)
        tf = ("FIELD TF", "WAIT", MUTED)
        if self.bev is not None:
            age = self.get_clock().now().nanoseconds / 1e9 - seconds(self.bev.cloud_stamp)
            live = 0 <= age < 0.6 and self.fresh("MAP", now)
            cloud = ("MID360", f"{age * 1000:.0f} ms", GREEN) if live else ("MID360", "STALE", AMBER)
            tf = ("FIELD TF", "VALID", GREEN) if live and self.bev.pose_valid else (
                "FIELD TF", "UNREADY", AMBER)
            if live and self.bev.pose_valid:
                pose = (self.bev.x, self.bev.y, self.bev.yaw)
        state = ("BR", "WAIT", MUTED)
        if self.state is not None:
            if not self.fresh("BR", now):
                state = ("BR", "STALE", AMBER)
            elif self.state.estop:
                state = ("BR", "ESTOP", AMBER)
            else:
                state = ("BR", "HOLDING" if self.state.holding else "EMPTY", GREEN)
        sync = ("SYNC", "WAIT", MUTED)
        if now - self.received.get("stats", -math.inf) < 2.5:
            rates = self.sensor_stats["hz"]
            cloud_rate = rates.get("cloud")
            if isinstance(cloud_rate, (int, float)) and cloud[1] != "STALE":
                cloud = ("MID360", f"{cloud_rate:.1f} Hz", GREEN if cloud_rate > 0 else MUTED)
            p95 = self.sensor_stats.get("pair_abs_p95_ms")
            if isinstance(p95, (int, float)):
                sync = ("SYNC P95", f"{p95:.1f} ms", GREEN)
        decision = (self.decision if self.fresh("POLICY", now) else "waiting for a fresh decision")
        return render_dashboard(
            raw, projection, self.cells, self.spec, self.layer, pose, self.targets,
            [self.status("RGB", now), self.status("PROJECT", now), cloud, tf, state, sync],
            decision, self.anchors[self.anchor_index] if self.anchors else None,
            self.capture_allowed, self.message, rgb_details=rgb_details,
            calibration_enabled=not self.anchor_locked,
        )

    def activate(self, action):
        layers = len(self.spec.height_edges) - 1 if self.cells is None else self.cells.shape[0]
        if action == "quit":
            self.running = False
        elif action == "match":
            self.match_rgb = not self.match_rgb
        elif action == "layer":
            self.layer = -1
        elif action in ("lower", "higher") and layers > 0:
            move = 1 if action == "higher" else -1
            self.layer = (self.layer + 1 + move) % (layers + 1) - 1
        elif action == "anchor" and self.anchors and not self.anchor_locked:
            self.anchor_index = (self.anchor_index + 1) % len(self.anchors)
        elif action == "capture":
            if self.capture_allowed:
                self.call(self.capture_client, Trigger.Request(), "Capture")
            else:
                self.message = "Set dataset_dir in the debug launch to enable capture."
        elif action == "calibrate":
            if self.anchor_locked:
                self.message = "Start TF is already set. Restart the session to re-anchor."
            elif self.anchors:
                anchor = self.anchors[self.anchor_index]
                self.call(self.calibration_client, CalibrateField.Request(anchor=anchor), "Start TF")
            else:
                self.message = "Set manual_tf:=true and define anchors in the field file."

    def call(self, client, request, title):
        if self.request is not None and not self.request.done():
            self.message = "Another request is still in progress."
            return
        if not client.service_is_ready():
            self.message = f"{title}: service not ready."
            return
        self.message = f"{title}: waiting for response..."
        try:
            self.request = client.call_async(request)
        except Exception as error:
            self.message = f"{title}: {error}"
            return
        self.request_started = time.monotonic()
        self.request.add_done_callback(lambda future: self.on_response(future, title))

    def on_response(self, future, title):
        if future is not self.request:
            return
        try:
            result = future.result()
            self.message = f"{title}: {result.message}"
            if result.success and title == "Start TF":
                self.anchor_locked = True
        except Exception as error:
            self.message = f"{title}: {error}"
        self.get_logger().info(self.message)

    def on_click(self, event, x, y, _flags, _userdata):
        if event == cv2.EVENT_LBUTTONUP:
            for action, (x0, y0, x1, y1) in BUTTONS.items():
                if x0 <= x <= x1 and y0 <= y <= y1:
                    self.activate(action)
                    break


def main():
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError("The debug viewer requires a desktop display. Use viewer:=false for headless launch.")
    rclpy.init()
    node = DebugView()
    window_created = False
    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
        window_created = True
        cv2.resizeWindow(WINDOW, *SIZE)
        cv2.setMouseCallback(WINDOW, node.on_click)
        next_draw = time.monotonic()
        while rclpy.ok() and node.running:
            rclpy.spin_once(node, timeout_sec=min(0.005, max(0.0, next_draw - time.monotonic())))
            now = time.monotonic()
            if now >= next_draw:
                image = node.render(now)
                cv2.imshow(WINDOW, np.ascontiguousarray(np.asarray(image)[..., ::-1]))
                next_draw = max(now, next_draw + node.period)
            key_code = cv2.waitKeyEx(1)
            if key_code >= 0:
                key = chr(key_code & 0xFF).lower()
                action = KEYS.get(ord(key))
                if action:
                    node.activate(action)
            try:
                if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
            except cv2.error:
                break
    except KeyboardInterrupt:
        pass
    finally:
        if window_created:
            try:
                cv2.destroyWindow(WINDOW)
            except cv2.error:
                pass
        node.destroy_node()
        rclpy.try_shutdown()
