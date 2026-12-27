"""One ramp segment, either passive ROS diagnostics or exclusive in-process UART."""
from collections import deque
import json
import math
import time

from geometry_msgs.msg import Point
from meic_livo_msgs.msg import RobotState, Task
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .grid import cloud_xyz, rotation
from .ramp import Ramp, Terrain, ZERO, load_route
from .protocol import Flag, BRAKE_OK, RAMPS, TURNS
from .timing import seconds
from .uart import Uart


def transform(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    xyz = np.array([t.x, t.y, t.z])
    if not np.isfinite(xyz).all():
        raise ValueError("Invalid TF")
    return xyz, rotation([q.x, q.y, q.z, q.w])


class RampUart(Uart):
    """Only the decoded serial stream can arm this single traversal."""
    def __init__(self):
        super().__init__(external_commands=False)
        if (self.p["command_timeout_s"] > .08 or self.p["link_timeout_s"] > .15
                or self.p["max_vxy_mps"] < .36):
            raise ValueError("Check ramp UART timeouts and velocity bounds")
        self.saw_idle = self.permit = self.locked = False
        self.started_at = None

    def valid_feedback(self, state):
        return not state.holding and state.status == RobotState.IDLE and not state.task_id

    def on_feedback(self, state):
        valid = (state is not None and not state.estop and not state.fault_code
                 and state.status_bits & BRAKE_OK and state.remaining_s != 0
                 and self.valid_feedback(state))
        if not valid or self.recovery_required:
            self.locked |= self.permit
            self.saw_idle = self.permit = False
        elif not state.ready:
            self.locked |= self.permit
            self.permit, self.saw_idle = False, True
        elif self.saw_idle and not self.locked:
            if not self.permit:
                self.started_at = time.monotonic()
            self.permit = True
        if not self.permit:
            self.revoke_permission()

    def allowed(self):
        now = time.monotonic()
        if (self.command is not None and self.command.mode == Task.NAV
                and now - self.command_at > self.p["command_timeout_s"]):
            self.locked = True
        return (self.permit and not self.locked and not self.recovery_required
                and 0 <= now - self.last_status <= self.p["link_timeout_s"])

    def tick(self):
        # Both the UART loop and the motion loop check expiry, in either callback order.
        if not self.allowed() and self.command is not None and self.command.mode == Task.NAV:
            self.locked = True
            self.revoke_permission()
        super().tick()

    def check_command(self, command):
        return (command.flag in RAMPS | TURNS | {Flag.DRIVE, Flag.STOP}
                and math.hypot(command.vx, command.vy) <= .36)

    def apply(self, command):
        if not self.check_command(command):
            self.locked = True
        self.set_direct(command if self.allowed() else ZERO)


class RampIO:
    def __init__(self, node, live):
        self.n, self.live = node, live

        def param(key, default):
            return node.declare_parameter(key, default).value

        profile = param("profile", "match")
        if profile not in ("match", "training"):
            raise ValueError("Unknown ramp profile")
        self.r = r = load_route(param("route", ""), param("direction", "up"),
                                training=profile == "training", live=live)
        self.c = Ramp(r)
        self.status = node.create_publisher(String, "/meic/ramp/status", 1)
        self.marks = node.create_publisher(MarkerArray, "/meic/ramp/markers", 1)
        self.setup_inputs(node)

    def setup_inputs(self, node):
        r = self.r
        self.last_cloud = -math.inf
        self.tf = Buffer(node=node)
        self.listener = TransformListener(self.tf, node)
        self.clouds = deque(maxlen=4)
        self.previous = None
        self.was_ready = False
        self.last_status = -math.inf
        self.last_reason = ""
        node.create_subscription(PointCloud2, r.cloud_topic, self.clouds.append, qos_profile_sensor_data)
        node.create_timer(.02, self.tick)

    def process(self, now):
        r, terrain = self.r, self.c.terrain
        while self.clouds:
            msg = self.clouds[0]
            stamp = seconds(msg.header.stamp)
            if stamp <= 0 or stamp <= terrain.stamp or now - stamp > .16:
                self.clouds.popleft()
                continue
            if stamp > now:
                if stamp - now > .10:
                    self.clouds.popleft()
                    self.c.unavailable("future_cloud")
                return
            try:
                if not msg.header.frame_id:
                    raise ValueError("Unframed point cloud")
                if msg.header.frame_id != r.frame:
                    tf = self.tf.lookup_transform(r.frame, msg.header.frame_id,
                                                  Time.from_msg(msg.header.stamp))
                    t, rot = transform(tf)
                xyz = cloud_xyz(msg, 120000)
                if msg.header.frame_id != r.frame:
                    xyz = xyz @ rot.T + t
                if len(xyz) and np.isfinite(xyz).all(axis=1).any():
                    self.last_cloud = stamp
                terrain.observe(stamp, xyz)
            except TransformException:
                return  # Retry the same acquisition stamp until the cloud deadline.
            except (ValueError, KeyError, TypeError, BufferError, OverflowError):
                self.c.unavailable("invalid_cloud")
            self.clouds.popleft()
            break

    def tick(self):
        clock = self.n.get_clock()
        now = clock.now().nanoseconds / 1e9
        if self.previous is not None and now < self.previous:
            self.c.unavailable("time_jump")
            self.clouds.clear()
            self.c.terrain = Terrain(self.r)
            self.last_status = -math.inf
        self.previous = now
        ready = not self.live or self.n.allowed()
        if ready and not self.was_ready:
            self.c.terrain = Terrain(self.r)
        self.was_ready = ready
        self.process(now)
        pose = self.pose()
        now = clock.now().nanoseconds / 1e9
        if self.live and (self.n.locked or (self.c.phase == "WAIT" and
                self.n.started_at is not None and time.monotonic() - self.n.started_at > 4.)):
            self.c.stop("start_or_link_revoked")
        command = self.c.tick(now, pose, ready=ready and (not self.live or self.n.allowed()))
        if self.live:
            self.n.apply(command)
        if now - self.last_status >= .10 or self.last_reason != (self.c.phase, self.c.reason):
            self.publish(now, pose, command)

    def pose(self):
        try:
            tf = self.tf.lookup_transform(self.r.frame, self.r.base_frame, Time())
            return self.r.pose(seconds(tf.header.stamp), *transform(tf))
        except (TransformException, ValueError):
            return None

    def publish(self, now, p, cmd):
        c = self.c
        status = dict(live=self.live, phase=c.phase, reason=c.reason, direction="down" if self.r.down else "up",
                      s_m=p.s if p else None, lateral_m=p.y if p else None, yaw_rad=p.yaw if p else None,
                      pitch_rad=p.pitch if p else None, predicted_edge_m=c.margin,
                      unknown_cells=c.terrain.missing, command=list(cmd))
        self.status.publish(String(data=json.dumps(status, allow_nan=False)))
        if self.last_reason != (c.phase, c.reason):
            self.n.get_logger().info(f"Ramp {c.phase} {c.reason}")
        self.last_reason = (c.phase, c.reason)
        self.last_status = now
        if self.marks.get_subscription_count():
            self.marks.publish(markers(c, now, p, self.n.get_clock().now().to_msg()))


def markers(ctrl, now, pose, stamp):
    r, grid = ctrl.r, ctrl.terrain
    out = MarkerArray()

    def point(s, y, z=None):
        x, left = r.origin[:2] + r.axes.T @ [s, y]
        return Point(x=float(x), y=float(left), z=float(r.surface(s) if z is None else z)+.02)

    def marker(kind, size, color):
        m = Marker()
        m.header.frame_id, m.header.stamp = r.frame, stamp
        m.ns, m.id, m.type = "ramp", len(out.markers), kind
        m.pose.orientation.w = 1.
        m.scale.x = m.scale.y = m.scale.z = size
        m.color.r, m.color.g, m.color.b, m.color.a = *color, .92
        out.markers.append(m)
        return m

    for y in (-r.width/2, 0., r.width/2):
        line = marker(Marker.LINE_STRIP, .022, (.95, .34, .21) if y else (.05, .96, .95))
        line.points = [point(s, y) for s in (-1., 0., r.run, r.run+1.)]
    cells = [marker(Marker.CUBE_LIST, .064, color) for color in
             ((.30, .38, .48), (.20, .83, .46), (1., .18, .17))]
    for i, s in enumerate(grid.centres):
        for j in range(8):
            age = now-grid.support[i, j]
            ttl = .32 if pose is None or s > pose.s+.6 else 2.1
            group = 2 if now-grid.danger[i, j] <= 2.5 else int(age <= ttl)
            cells[group].points.append(point(s, (j-3.5)*r.limit/4, grid.z[i, j] if group == 1 else None))
    envelope = marker(Marker.LINE_STRIP, .026, (1., .84, .22))
    if pose:
        cs, sn = math.cos(pose.yaw), math.sin(pose.yaw)
        for u, v in ((1, 1), (-1, 1), (-1, -1), (1, -1), (1, 1)):
            dx = u * (r.length/2 + r.height*abs(math.sin(pose.pitch)))
            dy = v * (r.breadth/2 + r.height*abs(math.sin(pose.roll)))
            envelope.points.append(point(pose.s+cs*dx-sn*dy, pose.y+sn*dx+cs*dy, pose.z))
    else:
        envelope.action = Marker.DELETE
    label = marker(Marker.TEXT_VIEW_FACING, .115, (1., .85, .28))
    label.pose.position = point(0., 0., r.origin[2]+.6)
    label.text = f"{ctrl.phase} {ctrl.reason}"
    if pose:
        label.text += f"  y {pose.y*1000:+.0f} mm"
    return out


def spin(live):
    rclpy.init()
    n = RampUart() if live else Node("ramp")
    try:
        RampIO(n, live)
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if live:
            n.close()
        n.destroy_node()
        rclpy.try_shutdown()


def main():
    spin(False)


def live_main():
    spin(True)
