from collections import deque
import math
import secrets

from action_msgs.msg import GoalStatus
from meic_livo_msgs.msg import Bev, RobotState, Task
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import String

from .timing import latest_at, seconds
from .policy import Field, Model, features, tensor


class Autonomy(Node):
    def __init__(self):
        super().__init__("autonomy")
        defaults = {
            "field": "", "model": "", "execute": False, "map_frame": "map", "nav_action": "/navigate_to_pose",
            "score_min": 0.65, "max_bev_age_s": 0.8, "max_cloud_age_s": 0.6,
            "max_state_age_s": 0.35, "nav_timeout_s": 60.0, "local_timeout_s": 15.0,
            "retry_cooldown_s": 2.0,
        }
        self.p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.field = Field(self.p["field"])
        self.model = Model(self.p["model"], self.field) if self.p["model"] else None
        if self.field.frame != self.p["map_frame"]:
            raise ValueError("Field frame must match Nav2 and mapper")
        if self.p["execute"] and (not self.model or not self.field.surveyed
                                  or self.get_parameter("use_sim_time").value):
            raise ValueError("Live execution requires a model, surveyed field and wall-clock ROS time")
        self.bev = self.state = None
        self.states = deque(maxlen=40)
        self.clock_jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1),
                          on_clock_change=True), post_callback=self.reset_inputs)
        self.create_subscription(Bev, "/meic/bev", self.on_bev, 2)
        self.create_subscription(RobotState, "/meic/robot_state", self.on_state, 10)
        self.nav = ActionClient(self, NavigateToPose, self.p["nav_action"])
        self.output = self.create_publisher(Task, "/meic/control", 1)
        self.preview = self.create_publisher(String, "/meic/decision", 5)
        self.phase = Task.STANDBY
        self.pending = self.handle = self.result = None
        self.action, self.target, self.task_id = 0, 0, 0
        self.cooldown = 0.0
        self.deadline = 0.0
        self.last_bev = None
        self.create_timer(0.05, self.tick)

    def on_bev(self, msg):
        self.bev = msg

    def on_state(self, msg):
        self.states.append(msg)
        if self.state is None or seconds(msg.header.stamp) >= seconds(self.state.header.stamp):
            self.state = msg

    def reset_inputs(self, _jump):
        self.bev = self.state = None
        self.states.clear()
        self.last_bev = None
        self.cooldown = 0.0

    def clock(self):
        return self.get_clock().now().nanoseconds / 1e9

    def healthy(self, now):
        b, s = self.bev, self.state
        return (b is not None and s is not None and b.pose_valid
                and b.header.frame_id == self.field.frame
                and all(map(math.isfinite, (b.x, b.y, b.yaw)))
                and (self.model is None or b.grid_id == self.model.grid_id)
                and 0 <= now - seconds(b.header.stamp) <= self.p["max_bev_age_s"]
                and 0 <= now - seconds(b.cloud_stamp) <= self.p["max_cloud_age_s"]
                and 0 <= now - seconds(s.header.stamp) <= self.p["max_state_age_s"])

    def armed(self, now):
        return (self.healthy(now) and self.state.ready and not self.state.estop
                and self.state.remaining_s != 0)

    def tick(self):
        now = self.clock()
        if self.p["execute"]:
            armed = self.armed(now)
            if self.phase != Task.STANDBY and (not armed or now >= self.deadline):
                self.finish("Inputs lost or task timed out", RobotState.FAILED)
            if self.phase == Task.LOCAL and self.state.task_id == self.task_id:
                if self.state.status in (RobotState.SUCCEEDED, RobotState.FAILED):
                    success = self.state.status == RobotState.SUCCEEDED
                    expected = self.action == Task.ACQUIRE
                    if success and self.state.holding != expected:
                        self.finish("MCU result conflicts with held-object feedback", RobotState.FAILED)
                    else:
                        self.finish("Local action succeeded" if success else "Local action failed",
                                    self.state.status)
            self.output.publish(self.control())
            if (not armed or self.phase != Task.STANDBY or self.pending is not None
                    or self.handle is not None or self.result is not None or now < self.cooldown
                    or self.state.status == RobotState.RUNNING):
                return
        if self.model is None or self.bev is None:
            return
        if self.model.grid_id != self.bev.grid_id:
            self.get_logger().error("BEV geometry differs from training", throttle_duration_sec=3.0)
            return
        if not self.healthy(now):
            return
        marker = seconds(self.bev.header.stamp)
        if marker == self.last_bev:
            return
        snapshot = latest_at(self.states, marker, self.p["max_state_age_s"])
        if snapshot is None:
            return
        self.last_bev = marker
        try:
            vector = features(tensor(self.bev), self.bev.x, self.bev.y, self.bev.yaw,
                              snapshot.holding, snapshot.remaining_s, snapshot.status)
            choice, score = self.model.select(vector, snapshot.holding, self.p["score_min"])
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=3.0)
            return
        self.preview.publish(String(data=f"{choice} {score:.3f}"))
        if self.p["execute"] and choice != "wait" and self.nav.server_is_ready():
            action, target = self.field.options[choice]
            if action == Task.INSPECT or self.state.holding == (action == Task.BUILD):
                self.start(action, target)

    def control(self):
        msg = Task()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.mode = Task.STANDBY if self.pending is not None else self.phase
        if self.phase == Task.LOCAL:
            msg.action, msg.target, msg.task_id = self.action, self.target, self.task_id
        return msg

    def start(self, action, target):
        x, y, yaw = self.field.targets[target]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.field.frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self.action, self.target = action, target
        self.deadline = self.clock() + self.p["nav_timeout_s"]
        try:
            self.pending = self.nav.send_goal_async(goal)
            self.phase = Task.NAV
            self.pending.add_done_callback(self.navigation_accepted)
        except Exception as error:
            self.finish(f"Could not send Nav2 goal: {error}", RobotState.FAILED)

    def navigation_accepted(self, future):
        if future is not self.pending:
            return
        self.pending = None
        try:
            self.handle = future.result()
            if not self.handle.accepted:
                self.handle = None
                self.finish("Nav2 rejected the goal", RobotState.FAILED)
                return
            self.result = self.handle.get_result_async()
        except Exception as error:
            self.finish(f"Nav2 goal response: {error}", RobotState.FAILED)
            return
        # Check again before exposing movement permission, including goals accepted after a timeout.
        now = self.clock()
        if self.phase != Task.NAV or now >= self.deadline or not self.armed(now):
            self.finish("Nav2 goal accepted after permission expired", RobotState.FAILED)
        self.result.add_done_callback(self.navigation_done)

    def navigation_done(self, future):
        if future is not self.result:
            return
        try:
            success = future.result().status == GoalStatus.STATUS_SUCCEEDED
        except Exception as error:
            # Without a result we cannot prove Nav2 stopped. Keep the goal handle and
            # block another goal until the node is restarted after checking Nav2.
            self.finish(f"Nav2 result unavailable: {error}", RobotState.FAILED)
            return
        self.result = self.handle = None
        if self.phase != Task.NAV:
            return
        now = self.clock()
        if not success or now >= self.deadline or not self.armed(now):
            self.finish("Nav2 failed or permission expired", RobotState.FAILED)
        elif self.action == Task.INSPECT:
            self.finish("Reached tower observation pose", RobotState.SUCCEEDED)
        elif (self.state.holding != (self.action == Task.BUILD)
              or self.state.status == RobotState.RUNNING):
            self.finish("Local action conditions changed during navigation", RobotState.FAILED)
        else:
            self.phase = Task.LOCAL
            self.task_id = secrets.randbelow(0xFFFFFFFF) + 1
            self.deadline = now + self.p["local_timeout_s"]

    def finish(self, message, status):
        if status == RobotState.FAILED:
            self.get_logger().warn(message)
        else:
            self.get_logger().info(message)
        self.phase = Task.STANDBY
        self.cooldown = self.clock() + self.p["retry_cooldown_s"]
        self.output.publish(self.control())
        if self.handle is not None:
            try:
                self.handle.cancel_goal_async()
            except Exception as error:
                self.get_logger().error(f"Nav2 cancellation request failed: {error}")


def main():
    rclpy.init()
    node = Autonomy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
