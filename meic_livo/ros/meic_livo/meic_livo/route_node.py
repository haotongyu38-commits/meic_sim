"""Dedicated UART owner for YAML missions or one pre-positioned stair traversal."""
import json
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from meic_livo_msgs.msg import RobotState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from .protocol import (CLIMBS, RAMPS, TURNS, Flag, IDLE, RUNNING, SUCCEEDED)
from .ramp import ZERO, Ramp
from .ramp_node import RampIO, RampUart, markers
from .routes import Journey, Option, load_plan
from .stairs import Feedback, Stairs, load_steps
from .timing import seconds


class RouteUart(RampUart):
    def __init__(self):
        super().__init__()
        self.state = self.segment = self.expected_load = None
        self.allow_loaded = False

    def valid_feedback(self, state):
        if (state.holding and not self.allow_loaded
                or self.expected_load is not None and self.expected_load != state.holding):
            return False
        if self.segment and state.ready and state.status_bits & self.segment.required != self.segment.required:
            return False
        if state.status == IDLE:
            return not state.task_id and not state.action_flag
        return (self.segment is not None and self.segment.flag in CLIMBS
                and state.action_flag == self.segment.flag and state.status in (RUNNING, SUCCEEDED))

    def on_feedback(self, state):
        super().on_feedback(state)
        self.state = state if self.permit else None
        if self.state is not None and state.status == SUCCEEDED:
            # Do not wait for the slower navigation timer to inhibit wheel motion.
            self.set_direct(ZERO)

    def check_command(self, command):
        if command == ZERO:
            return True
        if command.flag in CLIMBS:
            return (self.segment is not None and command.flag == self.segment.flag
                    and 0 <= command.vx <= .16 and abs(command.vy) <= .035
                    and self.state is not None and self.state.status != SUCCEEDED
                    and (self.link.running or command.vx == command.vy == 0))
        if self.link.task:
            return False
        if command.flag in RAMPS:
            return self.segment is not None and command.flag == self.segment.flag and super().check_command(command)
        if command.flag in TURNS:
            return command.vx == command.vy == 0
        limit = .24 if self.segment is None else .15
        return command.flag == Flag.DRIVE and math.hypot(command.vx, command.vy) <= limit+1e-9


class RouteIO(RampIO):
    def __init__(self, node, live, single):
        self.n, self.live, self.single = node, live, single
        cfg = node.declare_parameter("route", "").value
        self.mission = self.nav = self.handle = self.recorded = None
        self.nav_since = -math.inf
        if single:
            section = node.declare_parameter("section", "entry").value
            direction = node.declare_parameter("direction", "up").value
            profile = node.declare_parameter("profile", "match").value
            if direction not in ("up", "down") or profile not in ("match", "training"):
                raise ValueError("Invalid direction or profile")
            route = load_steps(cfg, section, live=live, down=direction == "down", training=profile == "training")
            self.option = Option("upper" if section == "upper" else "stairs", route)
            self.c = self.option.controller()
            if live:
                node.segment = self.option
        else:
            plan = load_plan(cfg, live=live)
            self.mission = Journey(plan)
            self.option, self.c = self.mission.option, self.mission.controller
            if live:
                node.allow_loaded = plan.cfg["loaded_upper_verified"] and self.mission.leg.startswith("upper")
                self.nav = ActionClient(node, NavigateToPose, plan.cfg["nav_action"])
                node.create_subscription(Twist, plan.cfg["nav_twist_topic"], self.velocity, qos_profile_sensor_data)
        if not live:
            node.create_subscription(RobotState, "/meic/robot_state", self.receive, 1)
        self.r = self.option.route
        self.path = node.create_publisher(Path, "/meic/route/path", 1)
        self.staging = node.create_publisher(PoseStamped, "/meic/route/staging", 1)
        self.status = node.create_publisher(String, "/meic/route/status", 1)
        self.marks = node.create_publisher(MarkerArray, "/meic/ramp/markers", 1)
        self.setup_inputs(node)

    def now(self):
        return self.n.get_clock().now().nanoseconds / 1e9

    def receive(self, state):
        self.recorded = state

    def velocity(self, msg):
        if self.mission.phase == "NAV" and self.handle is not None and self.n.allowed():
            self.n.set_twist(msg)

    def path_message(self):
        path = Path()
        path.header.frame_id = self.r.frame
        path.header.stamp = self.n.get_clock().now().to_msg()
        for x, y, z, yaw in self.r.path():
            goal = PoseStamped()
            goal.header = path.header
            goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = x, y, z
            goal.pose.orientation.z = math.sin(yaw/2)
            goal.pose.orientation.w = math.cos(yaw/2)
            path.poses.append(goal)
        return path

    def send_goal(self):
        token = self.mission.sent()
        goal = NavigateToPose.Goal()
        goal.pose = self.path_message().poses[0]
        # Nav2 is strictly planar. Keep the physical z only for validation and RViz.
        goal.pose.pose.position.z = 0.
        try:
            pending = self.nav.send_goal_async(goal)
            pending.add_done_callback(lambda f: self.accepted(token, f))
        except Exception:
            self.mission.stop("goal_transport_error")

    def accepted(self, token, future):
        try:
            handle = future.result()
            if not self.mission.accepted(token, handle.accepted, self.now()):
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            self.handle = handle
            self.n.twist_at = -math.inf
            self.nav_since = time.monotonic()
            handle.get_result_async().add_done_callback(lambda f: self.arrived(token, f))
        except Exception:
            self.mission.stop("accept_error")
            self.cancel()

    def arrived(self, token, future):
        if token != self.mission.token or self.mission.phase != "NAV":
            return
        self.n.apply(ZERO)
        try:
            status = future.result().status
        except Exception:
            self.mission.stop("nav_result_lost")
            self.cancel()
            return
        self.handle = None
        result = {GoalStatus.STATUS_SUCCEEDED: "success", GoalStatus.STATUS_ABORTED: "aborted"}
        self.mission.arrived(token, result.get(status, "cancelled"), self.now())
        self.sync()

    def cancel(self):
        handle, self.handle = self.handle, None
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:
                self.n.get_logger().error(f"Check Nav2 cancellation: {exc}")

    def sync(self):
        m = self.mission
        if m.controller is not self.c:
            if isinstance(self.c, Ramp) and self.marks.get_subscription_count():
                self.marks.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
            self.option, self.c, self.r = m.option, m.controller, m.option.route
            self.clouds.clear()
        self.n.expected_load = m.loaded
        self.n.segment = self.option if m.phase in ("CHECK", "SEGMENT", "HOLD") else None

    def fail(self, reason):
        if self.mission:
            self.mission.stop(reason)
            self.cancel()
        self.c.stop(reason)
        if self.live:
            self.n.locked = True
            self.n.apply(ZERO)
        return ZERO

    def automatic(self, now, pose, fb, bits):
        n, m = self.n, self.mission
        if m.phase == "ARM":
            if pose is None or not 0 <= now-self.last_cloud <= .16:
                if time.monotonic()-n.started_at > 4.:
                    return self.fail("startup_sensor_timeout")
                return ZERO
        nav_cmd = ZERO
        if m.phase == "NAV":
            mono = time.monotonic()
            if mono-max(self.nav_since, n.twist_at) > 1.:
                return self.fail("nav_velocity_timeout")
            if n.twist_at >= self.nav_since and 0 <= mono-n.twist_at <= .10:
                nav_cmd = n.nav_drive(.24)
        old = m.token
        out = m.tick(now, pose, fb, bits, nav_cmd, 0 <= now-self.last_cloud <= .16)
        self.sync()
        if m.phase == "FAULT":
            return self.fail(m.reason)
        if m.phase == "GOAL" and m.token == old and self.nav.server_is_ready():
            self.send_goal()
        return out

    def tick(self):
        now = self.now()
        n = self.n
        if self.previous is not None and now < self.previous:
            self.fail("clock_backwards")
            self.clouds.clear()
            self.last_status = -math.inf
        self.previous = now
        ready = not self.live or n.allowed()
        if ready and not self.was_ready:
            self.c.terrain = type(self.c.terrain)(self.r)
            if self.live:
                self.clouds.clear()
                self.last_cloud = -math.inf
        self.was_ready = ready
        self.process(now)
        p = self.pose()
        now = self.now()
        state = n.state if self.live else self.recorded
        fb = (Feedback(seconds(state.header.stamp), state.status, state.action_flag)
              if state is not None else None)
        cmd = ZERO
        if self.live:
            if n.locked or (n.started_at is not None and not n.allowed()):
                self.fail("permission_lost")
            elif ready and n.allowed() and state is not None:
                if self.single:
                    if self.c.phase == "WAIT" and time.monotonic()-n.started_at > 4.:
                        self.fail("start_timeout")
                    cmd = self.c.tick(now, p, fb)
                else:
                    cmd = self.automatic(now, p, fb, state.status_bits)
            n.apply(cmd)
        elif self.single:
            # Without a bag only preview as far as REQUEST. No synthetic lift ACK.
            ok = state is None or (state.ready and not state.holding and not state.estop
                                   and not state.fault_code and state.remaining_s != 0)
            cmd = self.c.tick(now, p, fb or Feedback(now), ok)
        m = self.mission
        key = (m.phase if m else "", self.c.phase, self.c.reason, self.option.name)
        if now-self.last_status >= .10 or key != self.last_reason:
            self.publish(now, p, cmd)
            self.last_reason, self.last_status = key, now

    def publish(self, now, p, cmd):
        c, m, r = self.c, self.mission, self.r
        status = dict(live=self.live, phase=m.phase if m else c.phase, segment=c.phase,
                      reason=(m.reason if m else "") or c.reason, route=self.option.name,
                      direction="down" if r.down else "up", s_m=p.s if p else None,
                      lateral_m=p.y if p else None, yaw_rad=p.yaw if p else None,
                      floor_z_m=p.z-r.base_z if p else None, goal_z_m=float(r.surface(r.run)),
                      predicted_edge_m=c.margin, missing_cells=c.terrain.missing,
                      vx_mps=cmd.vx, vy_mps=cmd.vy, flag=int(cmd.flag))
        if m:
            status.update(policy=m.plan.cfg["policy"], leg=m.leg, history=m.history,
                          candidates=[[o.name for o in options] for options in m.plan.choices])
        self.status.publish(String(data=json.dumps(status, allow_nan=False)))
        path = self.path_message()
        self.staging.publish(path.poses[0])
        self.path.publish(path)
        if isinstance(c, Ramp) and self.marks.get_subscription_count():
            self.marks.publish(markers(c, now, p, path.header.stamp))


def spin(live, single):
    rclpy.init()
    n = RouteUart() if live else Node("stairs" if single else "traverse")
    io = None
    try:
        io = RouteIO(n, live, single)
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        if live:
            n.close()
            if io:
                io.cancel()
        n.destroy_node()
        rclpy.try_shutdown()


def stairs():
    spin(False, True)


def stairs_uart():
    spin(True, True)


def traverse():
    spin(False, False)


def traverse_uart():
    spin(True, False)
