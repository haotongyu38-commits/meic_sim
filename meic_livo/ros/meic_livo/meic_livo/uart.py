import math
import time

from geometry_msgs.msg import Twist
from meic_livo_msgs.msg import Alignment, RobotState, Task
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import serial
from std_msgs.msg import Header

from .timing import seconds
from .protocol import (Decoder, Drive, ESTOP, Flag, HOLDING, Link, READY, Report,
                       IDLE, RUNNING, SUCCEEDED, FAILED)


class Uart(Node):
    def __init__(self, *, external_commands=True):
        super().__init__("uart")
        defaults = {
            "device": "/dev/ttyUSB0", "baud": 115200, "nav_twist_topic": "/cmd_vel",
            "alignment_frame": "gripper_link", "max_vxy_mps": 0.6,
            "link_timeout_s": 0.15, "command_timeout_s": 0.12, "alignment_timeout_s": 0.20,
        }
        self.p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        if self.get_parameter("use_sim_time").value:
            raise ValueError("Hardware UART requires use_sim_time=false")
        if not all(0 < self.p[k] <= 10 for k in ("max_vxy_mps",
                                                "link_timeout_s", "command_timeout_s",
                                                "alignment_timeout_s")):
            raise ValueError("Invalid UART velocity limits or timeouts")
        self.port = None
        self.next_open = 0.0
        self.decoder = Decoder()
        self.external = external_commands
        self.link = Link(self.p["link_timeout_s"])
        self.direct = Drive()
        self.local = self.local_result = None
        self.last_idle = -math.inf
        self.aligned_frames = 0
        self.last_status = -math.inf
        self.ready_since = self.ready_stamp = math.inf
        self.active_mode = Task.STANDBY
        self.recovery_required = False
        self.command = None
        self.command_at = self.twist_at = -math.inf
        self.mode_since = math.inf
        self.twist = (0.0, 0.0, 0.0)
        self.alignment = None
        self.last_alignment = 0.0
        self.publisher = self.create_publisher(RobotState, "/meic/robot_state", 10)
        # A dedicated terrain process supplies commands in-process. Never mix its
        # permits with Nav2, teleop, alignment or another ROS command publisher.
        if external_commands:
            self.create_subscription(Twist, self.p["nav_twist_topic"], self.set_twist, qos_profile_sensor_data)
            self.create_subscription(Task, "/meic/control", self.set_command, 1)
            self.create_subscription(Alignment, "/meic/alignment", self.set_alignment, qos_profile_sensor_data)
        self.create_timer(0.02, self.tick)

    def set_twist(self, msg):
        self.twist = msg.linear.x, msg.linear.y, msg.angular.z
        self.twist_at = time.monotonic()

    def set_command(self, msg):
        now = time.monotonic()
        stamp = seconds(msg.header.stamp)
        if self.command is not None and stamp < seconds(self.command.header.stamp):
            return
        if self.external and self.local_result is not None:
            if msg.mode != Task.STANDBY or stamp < self.local_result[0]:
                return
            self.local_result = None
        if self.command is None or (msg.mode, msg.task_id) != (self.command.mode, self.command.task_id):
            self.mode_since = now
            self.last_alignment = 0.0
            self.aligned_frames = 0
            self.local = self.alignment = None
        if (msg.mode == Task.STANDBY and stamp >= self.ready_stamp
                and now - self.last_status <= self.p["link_timeout_s"]
                and 0 <= self.ros_now() - stamp <= self.p["command_timeout_s"]):
            self.recovery_required = False
        self.command = msg
        self.command_at = now

    def set_alignment(self, msg):
        if msg.header.frame_id == self.p["alignment_frame"]:
            self.alignment = msg

    def set_direct(self, drive):
        if self.external:
            raise RuntimeError("Dedicated controller required")
        self.direct = drive
        mode = Task.STANDBY if drive == Drive() else Task.NAV
        self.set_command(Task(header=self.header(), mode=mode))

    def send(self, drive):
        local_id = self.local[1] if self.external and self.local else 0
        data = self.link.issue(drive, time.monotonic(), local_id)
        if self.port.write(data) != len(data):
            raise serial.SerialTimeoutException("short UART write")
        self.active_mode = Task.STANDBY if drive.flag == Flag.STOP else Task.NAV

    def update_status(self, seq, values, monotonic):
        raw = Report(*values)
        try:
            report = self.link.accept(seq, values, monotonic)
        except ValueError:
            self.stop_link()
            return
        if report is None:
            # A CRC-valid negative signal must still inhibit motion, but cannot
            # grant permission or refresh freshness if its sequence is stale.
            if not raw.healthy or not raw.bits & READY:
                self.revoke_permission()
                self.on_feedback(None)
            return
        self.last_status = monotonic
        ready = bool(report.bits & READY) and report.healthy
        if ready and not math.isfinite(self.ready_since):
            self.ready_since, self.ready_stamp = monotonic, self.ros_now()
        if not ready:
            self.revoke_permission()
        state = RobotState(
            header=self.header(), ready=ready and not self.recovery_required,
            estop=bool(report.bits & ESTOP), holding=bool(report.bits & HOLDING),
            status=report.status, task_id=report.task, remaining_s=report.remaining,
            action_flag=report.echo, status_bits=report.bits, ack_seq=report.ack,
            fault_code=report.fault,
        )
        if report.status == IDLE:
            self.last_idle = monotonic
        if self.external and ready:
            if self.local_result is not None:
                # A 20 Hz task owner can miss a single result between faster IDLE frames.
                _, state.task_id, state.action_flag = self.local_result
                state.status = SUCCEEDED
            elif report.status == SUCCEEDED and self.local == (report.echo, report.task):
                self.local_result = (seconds(state.header.stamp), report.task, report.echo)
                self.command = self.local = None
            elif report.status != IDLE and self.local != (report.echo, report.task):
                self.revoke_permission()
                state.ready = False
        self.on_feedback(state)
        self.publisher.publish(state)

    def on_feedback(self, state):
        """Hook for a controller using verified incoming UART frames directly."""

    def ros_now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def header(self):
        return Header(stamp=self.get_clock().now().to_msg())

    def revoke_permission(self):
        if (self.active_mode != Task.STANDBY
                or (self.command is not None and self.command.mode != Task.STANDBY)):
            self.recovery_required = True
        self.ready_since = self.ready_stamp = math.inf
        self.command = self.alignment = self.local = self.local_result = None
        self.direct = Drive()
        self.aligned_frames = 0
        self.twist_at = -math.inf

    def stop_link(self):
        self.revoke_permission()
        self.last_status = -math.inf
        self.link = Link(self.p["link_timeout_s"])
        self.on_feedback(None)
        self.publisher.publish(RobotState(header=self.header(), remaining_s=-1))

    def nav_drive(self, limit):
        vx, vy, yaw = self.twist
        if not all(map(math.isfinite, self.twist)):
            return Drive()
        speed = math.hypot(vx, vy)
        if speed < .005:
            if abs(yaw) < .02:
                return Drive()
            return Drive(flag=Flag.TURN_LEFT if yaw > 0 else Flag.TURN_RIGHT)
        scale = min(1., self.p["max_vxy_mps"]/speed, limit/speed)
        return Drive(vx*scale, vy*scale, Flag.DRIVE)

    def local_drive(self, msg, now, mono):
        # Only use this proportional correction with parallel gripper and body axes.
        flag = Flag.ACQUIRE if msg.action == Task.ACQUIRE else Flag.PLACE
        if self.local is not None:
            return Drive(flag=flag) if self.local == (flag, msg.task_id) else Drive()
        obs = self.alignment
        if obs is None or obs.task_id != msg.task_id:
            self.aligned_frames = 0
            return Drive()
        stamp = seconds(obs.header.stamp)
        offsets = obs.forward_m, obs.left_m, obs.up_m, obs.yaw_rad
        if (not 0 <= now-stamp <= self.p["alignment_timeout_s"] or stamp < self.last_alignment
                or not all(map(math.isfinite, offsets)) or max(map(abs, offsets)) > .40
                or abs(obs.up_m) > .03 or abs(obs.yaw_rad) > .05):
            self.aligned_frames = 0
            return Drive()
        distance = math.hypot(*offsets[:2])
        if stamp > self.last_alignment:
            if stamp-self.last_alignment > self.p["alignment_timeout_s"]:
                self.aligned_frames = 0
            self.last_alignment = stamp
            self.aligned_frames = self.aligned_frames + 1 if distance <= .015 else 0
        if distance > .015:
            scale = min(.8, min(.08, self.p["max_vxy_mps"])/distance)
            return Drive(obs.forward_m*scale, obs.left_m*scale, Flag.DRIVE)
        if (self.aligned_frames >= 3 and self.last_idle >= self.mode_since
                and mono-self.last_idle <= self.p["link_timeout_s"]):
            self.local = (flag, msg.task_id)
            return Drive(flag=flag)
        return Drive()

    def tick(self):
        mono = time.monotonic()
        if self.port is None:
            if mono < self.next_open:
                return
            try:
                self.port = serial.Serial(self.p["device"], self.p["baud"], timeout=0,
                                          write_timeout=0.01, exclusive=True)
                self.port.reset_input_buffer()
                self.decoder = Decoder()
            except (OSError, serial.SerialException) as error:
                self.disconnect(mono, error)
                return
        try:
            # Detect a receive gap before accepting new status frames.
            if math.isfinite(self.last_status) and mono - self.last_status > self.p["link_timeout_s"]:
                self.stop_link()
                self.decoder = Decoder()
                self.port.reset_input_buffer()
            for _, seq, values in self.decoder.feed(self.port.read(2048)):
                self.update_status(seq, values, mono)
            mono = time.monotonic()
            msg = self.command
            ros_now = self.ros_now()
            timeout = self.p["command_timeout_s"]
            enabled = (msg is not None and not self.recovery_required
                       and self.ready_since <= self.command_at and mono - self.command_at <= timeout
                       and seconds(msg.header.stamp) >= self.ready_stamp
                       and 0 <= ros_now - seconds(msg.header.stamp) <= timeout)
            out = Drive()
            if enabled and msg.mode == Task.NAV:
                if not self.external:
                    out = self.direct
                elif self.twist_at >= self.mode_since and mono - self.twist_at <= timeout:
                    out = self.nav_drive(self.p["max_vxy_mps"])
            elif (enabled and self.external and msg.mode == Task.LOCAL and msg.task_id and msg.target
                    and msg.action in (Task.ACQUIRE, Task.BUILD)):
                out = self.local_drive(msg, ros_now, mono)
            if self.external and self.local is not None and not enabled:
                self.revoke_permission()
            self.send(out)
        except (OSError, serial.SerialException, ValueError) as error:
            self.disconnect(mono, error)

    def disconnect(self, mono, error):
        self.get_logger().warn(f"UART link: {error}", throttle_duration_sec=3.0)
        self.stop_link()
        port, self.port = self.port, None
        self.next_open = mono + 1.0
        if port is not None:
            try:
                port.close()
            except OSError as close_error:
                self.get_logger().warn(f"UART close: {close_error}", throttle_duration_sec=3.0)

    def close(self):
        if self.port is not None:
            try:
                self.send(Drive())
            except (OSError, serial.SerialException):
                pass
            finally:
                self.port.close()


def main():
    rclpy.init()
    node = Uart()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
