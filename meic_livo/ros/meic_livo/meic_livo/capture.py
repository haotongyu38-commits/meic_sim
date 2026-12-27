from collections import deque
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from meic_livo_msgs.msg import Bev, RobotState
import numpy as np
from PIL import Image
import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from std_srvs.srv import Trigger

from .timing import latest_at, seconds
from .policy import Field, FORMAT, tensor


class Capture(Node):
    def __init__(self):
        super().__init__("capture")
        root = self.declare_parameter("dataset_dir", "").value
        self.root = Path(root).expanduser() if root else None
        self.age = self.declare_parameter("sample_max_age_s", 0.8).value
        self.state_age = self.declare_parameter("max_state_age_s", 0.35).value
        self.field = Field(self.declare_parameter("field", "").value)
        self.states = deque(maxlen=40)
        self.bev = None
        self.clock_jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                          on_clock_change=True), post_callback=self.reset_inputs)
        self.create_subscription(Bev, "/meic/bev", self.on_bev, 2)
        self.create_subscription(RobotState, "/meic/robot_state", self.states.append, 10)
        self.create_service(Trigger, "/meic/capture_sample", self.save)

    def on_bev(self, msg):
        self.bev = msg

    def reset_inputs(self, _jump):
        self.states.clear()
        self.bev = None

    def save(self, _, reply):
        bev = self.bev
        now = self.get_clock().now().nanoseconds / 1e9
        if self.root is None:
            reply.message = "Pass dataset_dir:=/absolute/path/to/datasets/session"
            return reply
        if (bev is None or not bev.pose_valid or bev.header.frame_id != self.field.frame
                or not 0 <= now - seconds(bev.header.stamp) <= self.age
                or not 0 <= now - seconds(bev.cloud_stamp) <= self.age):
            reply.message = "No fresh BEV / cloud / field pose"
            return reply
        stamp = seconds(bev.header.stamp)
        state = latest_at(self.states, stamp, self.state_age)
        if state is None:
            reply.message = "No recent robot_state at BEV time; replay or publish BR state"
            return reply
        name = f"{bev.header.stamp.sec:010d}_{bev.header.stamp.nanosec:09d}"
        metadata = {
            "format": FORMAT, "grid": bev.grid_id, "field": self.field.id,
            "stamp_ns": bev.header.stamp.sec * 10**9 + bev.header.stamp.nanosec,
            "cloud_stamp": seconds(bev.cloud_stamp),
            "state_stamp": seconds(state.header.stamp),
            "x": bev.x, "y": bev.y, "yaw": bev.yaw, "holding": state.holding,
            "remaining_s": state.remaining_s, "last_status": state.status, "task_id": state.task_id,
            "ready": state.ready, "estop": state.estop, "labels": self.field.labels,
        }
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            cells = tensor(bev)
            rgb = cells[..., :3].copy()
            rgb[(cells[..., 3] > 0) & (cells[..., 4] == 0)] = (75, 75, 75)
            preview = np.concatenate(rgb[:, ::-1, :, :], axis=1)
            file = self.root / f"{name}.npz"
            # Publish finished samples atomically; repeated captures cannot overwrite a label.
            save_sample(file, cells, metadata, preview)
        except (OSError, ValueError) as error:
            reply.message = str(error)
            return reply
        reply.success, reply.message = True, str(file)
        return reply


def save_sample(file, cells, metadata, preview):
    png = file.with_suffix(".png")
    with NamedTemporaryFile(dir=file.parent) as sample, NamedTemporaryFile(dir=file.parent) as image:
        np.savez_compressed(sample, cells=cells, metadata=json.dumps(metadata, allow_nan=False))
        Image.fromarray(preview).save(image, format="PNG")
        sample.flush()
        image.flush()
        os.link(image.name, png)
        try:
            os.link(sample.name, file)
        except OSError:
            png.unlink()
            raise


def main():
    rclpy.init()
    node = Capture()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
