from collections import deque
from functools import partial
from importlib import import_module
from pathlib import Path
import math
import os
import select
import tty
import sys
from tempfile import TemporaryDirectory
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from PIL import Image

from meic_livo.grid import Grid
from meic_livo.protocol import (CommandDecoder, Drive, Flag, Link, BRAKE_OK, LIFT_UP_OK,
                                Decoder, READY, STATUS, ESTOP, encode, HOLDING)
from meic_livo.timing import latest_at


def timestamp(sec):
    ns = round(sec * 1e9)
    return SimpleNamespace(sec=ns // 10**9, nanosec=ns % 10**9)


class Message:
    def __init__(self, **fields):
        self.header = SimpleNamespace(stamp=timestamp(0), frame_id="")
        self.__dict__.update(fields)


class TransformMessage(Message):
    def __init__(self):
        super().__init__()
        self.transform = SimpleNamespace(translation=SimpleNamespace(), rotation=SimpleNamespace())


class Task(Message):
    STANDBY, NAV, LOCAL = range(3)
    ACQUIRE, BUILD, INSPECT = range(1, 4)
    task_id = 0


class RobotState(Message):
    IDLE, RUNNING, SUCCEEDED, FAILED = range(4)


class TfUnavailable(Exception):
    pass


def load_adapters():
    """Keep the adapter control-flow tests runnable on hosts without ROS drivers."""
    definitions = {
        "action_msgs.msg": {"GoalStatus": SimpleNamespace(STATUS_SUCCEEDED=4)},
        "visualization_msgs.msg": {"Marker": Message, "MarkerArray": Message},
        "nav_msgs.msg": {"Path": Message},
        "geometry_msgs.msg": {"PoseStamped": Message, "Point": Message, "Twist": Message, "TransformStamped": TransformMessage},
        "meic_livo_msgs.msg": {"Alignment": Message, "Bev": Message, "RobotState": RobotState,
                             "Task": Task},
        "meic_livo_msgs.srv": {"CalibrateField": object},
        "nav2_msgs.action": {"NavigateToPose": object},
        "rclpy": {},
        "rclpy.action": {"ActionClient": object},
        "rclpy.clock": {"ClockType": object, "JumpThreshold": object},
        "rclpy.duration": {"Duration": object},
        "rclpy.node": {"Node": object},
        "rclpy.qos": {"qos_profile_sensor_data": object, "QoSProfile": object,
                      "ReliabilityPolicy": object},
        "rclpy.time": {"Time": object},
        "sensor_msgs.msg": {"CameraInfo": Message, "Image": Message, "PointCloud2": Message},
        "std_msgs.msg": {"Header": Message, "String": Message},
        "std_srvs.srv": {"Trigger": object},
        "tf2_ros": {"Buffer": object, "TransformException": TfUnavailable, "TransformListener": object,
                    "StaticTransformBroadcaster": object},
        "cv2": {"error": ValueError},
        "cv_bridge": {"CvBridge": object, "CvBridgeError": ValueError},
        "serial": {"SerialException": OSError},
    }
    modules = {}
    for name, members in definitions.items():
        modules[name] = ModuleType(name)
        vars(modules[name]).update(members)
    with patch.dict(sys.modules, modules):
        return tuple(import_module(f"meic_livo.{name}")
                     for name in ("mapper", "capture", "autonomy", "uart", "manual_tf", "debug_view", "ramp_node", "route_node"))


mapper, capture, autonomy, uart, manual_tf, debug_view, ramp_node, route_node = load_adapters()


def message(sec, frame="", **fields):
    return Message(header=SimpleNamespace(stamp=timestamp(sec), frame_id=frame), **fields)


class MapperTests(unittest.TestCase):
    def test_calibrated_time_and_framed_camera_info(self):
        old = message(4.97, "front")
        future = message(5.01, "front")
        self.assertIs(latest_at([old, future], 5, 0.06), old)
        self.assertIs(latest_at([old, future], 5, 0.06, offset=-0.02), future)
        static = message(0, "front")
        self.assertIs(latest_at([static, message(4.98, "rear")], 5, 0.06, frame="front",
                                allow_static=True), static)

    def test_late_camera_transform_retries_without_removing_geometry(self):
        node = mapper.Mapper.__new__(mapper.Mapper)
        node.p = {"cloud_tf_wait_s": 0.2, "rgb_time_offset_s": 0.0, "rgb_slop_s": 0.025,
                  "rgb_pair_wait_s": 0.04}
        node.rgb = [message(5.005, "front")]
        node.stats = Mock()
        node.color_jobs = deque([(5.0, "xyz", "inside", "cells"), (5.02, "new xyz", "inside", "cells")])
        node.fuse_color = Mock(side_effect=[TfUnavailable(), True, True])
        node.process_color(5.01)
        self.assertEqual(len(node.color_jobs), 2)
        node.process_color(5.03)
        node.process_color(5.065)
        self.assertFalse(node.color_jobs)
        used = [call.args[0] for call in node.fuse_color.call_args_list]
        self.assertTrue(all(img is node.rgb[0] for img in used))


    def test_depth_screening_uses_its_own_pose_and_does_not_paint_wrong_pixels(self):
        node = mapper.Mapper.__new__(mapper.Mapper)
        node.p = {"rgb_time_offset_s": 0.0, "depth_topic": "/depth", "require_depth": True,
                  "depth_gate_m": 0.12, "depth_clear_hz": 0.0}
        img = message(5.0, "front", height=16, width=16)
        depth_stamp = timestamp(5.01)
        node.info = [message(5.0, "front", distortion_model="plumb_bob",
                             k=[100., 0., 8., 0., 100., 8., 0., 0., 1.])]
        rgb = np.zeros((16, 16, 3), dtype=np.uint8)
        rgb[8, 8] = (218, 45, 20)
        depth = np.zeros((16, 16), dtype=np.float32)
        depth[8, 12] = 2.0
        node.decoded = Mock(return_value=rgb)
        node.aligned_depth = Mock(return_value=(depth, depth_stamp))
        node.projection = Mock()
        node.projection.get_subscription_count.return_value = 0
        node.grid = Grid(-1, -1, 20, 20, 0.1, [0.0, 3.0], 8, 4)

        def project(_img, stamp, _info, _rgb):
            t = [0., 0., 0.] if stamp is img.header.stamp else [0.08, 0., 0.]
            return partial(mapper.Mapper.project, r=np.eye(3), t=t, width=16, height=16,
                           k=np.array(node.info[0].k).reshape(3, 3), d=np.array([]))

        node.camera_projector = project
        xyz = np.array([[0., 0., 2.]])
        inside, cells = node.grid.cells_for(xyz)
        node.grid.hit(cells, 5.0)
        self.assertTrue(node.fuse_color(img, xyz, inside, cells, 5.02, False))
        np.testing.assert_array_equal(node.grid.render(5.02).reshape(-1, 7)[cells, :3],
                                      [[218, 45, 20]])


class AutonomyTests(unittest.TestCase):
    def setUp(self):
        self.node = autonomy.Autonomy.__new__(autonomy.Autonomy)
        self.node.p = {"execute": True, "max_bev_age_s": 0.8, "max_cloud_age_s": 0.6,
                       "max_state_age_s": 0.35, "retry_cooldown_s": 2.0}
        self.node.clock = lambda: 5.0
        self.node.get_clock = Mock()
        self.node.get_logger = Mock()
        self.node.field = SimpleNamespace(frame="map")
        self.node.model = SimpleNamespace(grid_id="grid")
        self.node.output = Mock()
        self.node.bev = message(4.99, "map", cloud_stamp=timestamp(4.95), pose_valid=True,
                                x=0.0, y=0.0, yaw=0.0, grid_id="grid")
        self.node.state = message(4.98, ready=True, estop=False, remaining_s=10,
                                  status=RobotState.IDLE, holding=True)
        self.node.phase = Task.NAV
        self.node.action = Task.BUILD
        self.node.deadline = 7.0
        self.node.pending = None
        self.node.handle, self.node.result = Mock(), Mock()

    def test_match_clock_zero_revokes_navigation(self):
        self.node.state.remaining_s = 0
        handle = self.node.handle
        self.node.tick()
        self.assertEqual(self.node.phase, Task.STANDBY)
        self.assertEqual(self.node.output.publish.call_args.args[0].mode, Task.STANDBY)
        handle.cancel_goal_async.assert_called_once()

    def test_late_nav_success_cannot_open_local_control(self):
        self.node.deadline = 4.99
        result = self.node.result
        result.result.return_value = SimpleNamespace(status=4)
        self.node.navigation_done(result)
        self.assertEqual(self.node.phase, Task.STANDBY)
        self.assertIsNone(self.node.result)

    def test_cancel_failure_still_publishes_standby(self):
        self.node.handle.cancel_goal_async.side_effect = RuntimeError("server not responding")
        self.node.finish("timed out", RobotState.FAILED)
        self.assertEqual(self.node.output.publish.call_args.args[0].mode, Task.STANDBY)
        self.assertIsNotNone(self.node.handle)


class UartTests(unittest.TestCase):
    def setUp(self):
        self.node = uart.Uart.__new__(uart.Uart)
        self.node.p = {"link_timeout_s": 0.35, "command_timeout_s": 0.25, "max_vxy_mps": 0.6,
                       "alignment_timeout_s": .20}
        self.node.port = Mock()
        self.node.port.read.return_value = b""
        self.node.port.write.side_effect = len
        self.node.publisher = Mock()
        self.node.link = Link(.35)
        self.node.external = True
        self.node.direct = Drive()
        self.node.local = self.node.local_result = None
        self.node.last_idle = -math.inf
        self.node.aligned_frames = 0
        self.node.last_status = self.node.command_at = self.node.twist_at = -math.inf
        self.node.mode_since = self.node.ready_since = self.node.ready_stamp = math.inf
        self.node.active_mode, self.node.recovery_required = Task.STANDBY, False
        self.node.command = self.node.alignment = None
        self.node.twist = (0, 0, 0)
        self.node.decoder = Decoder()
        self.node.header = lambda: message(self.node.ros_now()).header
        self.mono = 1.0
        self.node.ros_now = lambda: self.mono + 10
        self.patch = patch.object(uart.time, "monotonic", lambda: self.mono)
        self.patch.start()
        self.addCleanup(self.patch.stop)

    def command(self, mode, stamp=None):
        self.node.set_command(Task(mode=mode, header=SimpleNamespace(
            stamp=timestamp(self.node.ros_now() if stamp is None else stamp))))

    def wire_control(self):
        return CommandDecoder().feed(self.node.port.write.call_args.args[0])[0].drive

    def reply(self, seq, bits, status=0, task=0, action=0, fault=0):
        n = self.node
        if not n.link.sent or n.link.sent[-1][0] == n.link.last_ack:
            n.tick()
        ack = n.link.sent[-1][0]
        n.update_status(seq, (bits | BRAKE_OK, status, task, 100, action, ack, fault), self.mono)

    def test_link_recovery_requires_fresh_standby_then_new_command(self):
        self.reply(65535, READY)
        self.mono = 1.01
        self.command(Task.NAV)
        self.node.twist, self.node.twist_at = (0.4, 0.0, 0.0), self.mono
        self.node.tick()
        self.assertEqual(self.wire_control().vx, .4)
        self.mono = 1.02
        self.reply(0, READY)
        self.mono = 1.2
        self.reply(0, READY)
        self.assertEqual(self.node.last_status, 1.02)
        self.mono = 1.4
        self.node.tick()
        self.assertEqual(self.wire_control(), Drive())
        self.reply(1, READY)
        self.assertFalse(self.node.publisher.publish.call_args.args[0].ready)
        self.mono = 1.41
        self.command(Task.NAV)
        self.node.tick()
        self.assertEqual(self.wire_control(), Drive())
        self.command(Task.STANDBY, stamp=11.39)
        self.assertTrue(self.node.recovery_required)
        self.command(Task.STANDBY)
        self.mono = 1.42
        self.command(Task.NAV)
        self.node.twist, self.node.twist_at = (1e308, 0.0, 0.0), self.mono
        self.node.tick()
        self.assertEqual(self.wire_control().vx, .6)


    def as_ramp(self, cls=ramp_node.RampUart):
        n = cls.__new__(cls)
        n.__dict__.update(self.node.__dict__)
        self.node = n
        n.saw_idle = n.permit = n.locked = False
        n.started_at = None
        n.header = lambda: message(n.ros_now()).header
        n.p.update(command_timeout_s=.08, link_timeout_s=.15)
        n.external = False
        n.link = Link(.15)
        return n

    def test_ramp_requires_start_transition_and_locks_after_loss(self):
        n = self.as_ramp()
        for seq, flags, expected in [(1, READY, 0), (2, 0, 0), (3, READY, 190),
                                     (4, 0, 0), (5, READY, 0)]:
            self.mono += .02
            self.reply(seq, flags)
            n.apply(Drive(.19, .01, Flag.RAMP_UP))
            n.tick()
            control = self.wire_control()
            self.assertEqual(control.vx, expected/1000)
            if expected:
                self.assertEqual(control, Drive(.19,.01,Flag.RAMP_UP))
            else:
                self.assertEqual(control, Drive())
        self.assertTrue(n.locked)

    def test_ramp_stale_commands_revoke_and_disconnect_cannot_restart(self):
        n = self.as_ramp()
        self.reply(0, 0)
        self.reply(1, READY)
        n.apply(Drive(.19,0,Flag.RAMP_UP))
        n.tick()
        self.assertEqual(self.wire_control().flag, Flag.RAMP_UP)
        self.mono += .10
        n.tick()
        self.assertEqual(self.wire_control(), Drive())
        self.assertTrue(n.locked)
        self.mono += .06
        n.tick()
        self.assertTrue(n.locked)
        self.reply(2, READY)
        self.assertFalse(n.allowed())


    def test_ramp_control_over_real_pty_and_bad_crc(self):
        n = self.as_ramp()
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        tty.setraw(slave)
        os.set_blocking(slave, False)
        n.port = SimpleNamespace(write=partial(os.write, slave),
                                 read=lambda size: os.read(slave, size)
                                 if select.select([slave], [], [], .01)[0] else b"")
        frames = CommandDecoder()
        n.tick()
        os.read(master, 256)

        def peer(seq, flags, expected, broken=False):
            self.mono += .02
            buf = bytearray(encode(STATUS, seq, flags | BRAKE_OK, 0, 0, 100, 0, n.link.sent[-1][0], 0))
            if broken:
                buf[-1] ^= 0x80
            os.write(master, buf)
            n.tick()
            self.assertTrue(select.select([master], [], [], .2)[0])
            data = os.read(master, 256)
            self.assertEqual((data[:4], len(data)), (b"MEIC", 22))
            decoded = frames.feed(data)
            self.assertEqual(decoded[0].drive.vx, expected/1000)
            n.apply(Drive(.19,0,Flag.RAMP_UP))

        peer(1, 0, 0)
        peer(2, READY, 0, broken=True)
        self.assertFalse(n.permit)
        peer(3, READY, 0)
        peer(4, READY, 190)
        peer(5, READY | ESTOP, 0)
        peer(6, READY, 0)
        self.assertTrue(n.locked)


    def test_stairs_uart_request_run_success_and_old_reply(self):
        n = self.as_ramp(route_node.RouteUart)
        n.state, n.expected_load, n.allow_loaded = None, None, False
        n.segment = SimpleNamespace(flag=Flag.STAIRS, required=BRAKE_OK|LIFT_UP_OK)
        self.reply(1,0)
        self.mono += .02
        self.reply(2,READY | LIFT_UP_OK)
        self.assertTrue(n.allowed())
        n.apply(Drive(flag=Flag.STAIRS))
        n.tick()
        request = CommandDecoder().feed(n.port.write.call_args.args[0])[0]
        self.assertTrue(request.task)
        self.assertEqual(request.drive,Drive(flag=Flag.STAIRS))
        self.mono += .02
        self.reply(3,READY | LIFT_UP_OK,1,request.task,2)
        n.apply(Drive(.11,0.,Flag.STAIRS))
        n.tick()
        self.assertEqual(self.wire_control(),Drive(.11,0.,Flag.STAIRS))
        self.mono += .02
        self.reply(4,READY | LIFT_UP_OK,2,request.task,2)
        n.tick()
        self.assertEqual(self.wire_control(),Drive())
        self.assertTrue(n.allowed())
        self.reply(5,READY | LIFT_UP_OK,1,request.task,2)
        self.assertTrue(n.locked)

    def test_stairs_uart_wrong_direction_and_pre_ack_motion(self):
        for invalid in (Drive(.06,0.,Flag.STAIRS), Drive(flag=Flag.STAIRS_DOWN),
                        Drive(.1,0.,Flag.RAMP_DOWN)):
            n = self.as_ramp(route_node.RouteUart)
            n.state, n.expected_load, n.allow_loaded = None, None, False
            n.segment = SimpleNamespace(flag=Flag.STAIRS, required=BRAKE_OK | LIFT_UP_OK)
            self.reply(1,0)
            self.mono += .02
            self.reply(2, READY | LIFT_UP_OK)
            self.assertTrue(n.allowed())
            n.apply(invalid)
            self.assertTrue(n.locked)
            self.assertEqual(n.direct, Drive())

    def test_fault_or_stale_estop_stops_even_without_new_ack(self):
        n = self.as_ramp()
        self.reply(1,0)
        self.mono += .02
        self.reply(2,READY)
        n.apply(Drive(.2,0.,Flag.RAMP_UP))
        n.tick()
        self.assertNotEqual(self.wire_control(),Drive())
        self.reply(2,READY | ESTOP)
        n.tick()
        self.assertEqual(self.wire_control(),Drive())
        self.assertTrue(n.locked)

    def test_vision_alignment_needs_distinct_frames_then_latches_result(self):
        n = self.node
        self.reply(1, READY)
        self.mono += .02
        n.set_command(Task(mode=Task.LOCAL,task_id=15,target=4,action=Task.ACQUIRE,
                           header=message(n.ros_now()).header))
        def observe(dx):
            n.alignment = message(n.ros_now(), task_id=15,forward_m=dx,left_m=0.,up_m=0.,yaw_rad=0.)
            n.tick()
            return self.wire_control()
        self.assertEqual(observe(.2),Drive(.08,0.,Flag.DRIVE))
        self.reply(2,READY)
        self.mono += .02
        self.assertEqual(observe(.01),Drive())
        self.assertEqual(observe(.01),Drive())
        self.mono += .02
        self.assertEqual(observe(.01),Drive())
        self.mono += .02
        self.assertEqual(observe(.01),Drive(flag=Flag.ACQUIRE))
        self.reply(3,READY,1,15,Flag.ACQUIRE)
        n.tick()
        self.reply(4,READY | HOLDING,2,15,Flag.ACQUIRE)
        n.tick()
        self.assertEqual(self.wire_control(),Drive())
        self.reply(5,READY | HOLDING)
        state = n.publisher.publish.call_args.args[0]
        self.assertEqual((state.status, state.task_id), (2,15))
        self.command(Task.STANDBY)
        self.assertIsNone(n.local_result)


class RampAdapterTests(unittest.TestCase):
    def setUp(self):
        self.io = ramp_node.RampIO.__new__(ramp_node.RampIO)
        route = Path(__file__).resolve().parents[1] / 'ros/meic_livo/config/ramp.example.yaml'
        self.io.r = ramp_node.load_route(route, 'up')
        self.io.c = ramp_node.Ramp(self.io.r)
        self.io.clouds, self.io.tf = deque(), Mock()

    def test_delayed_cloud_transform_and_acquisition_time(self):
        cloud = message(4.95, "camera_init", height=1, width=1, point_step=12, row_step=12,
                        is_bigendian=False, data=np.array([.05, .05, .0], dtype='<f4').tobytes(),
                        fields=[SimpleNamespace(name=name, offset=i*4, count=1, datatype=7)
                                for i, name in enumerate("xyz")])
        self.io.clouds.append(cloud)
        tf = TransformMessage()
        tf.transform.translation = SimpleNamespace(x=1., y=.0, z=.18)
        tf.transform.rotation = SimpleNamespace(x=.0, y=.0, z=.0, w=1.)
        self.io.tf.lookup_transform.side_effect = [TfUnavailable(), tf]
        with patch.object(ramp_node, 'Time', SimpleNamespace(from_msg=lambda x: x)):
            self.io.process(5.)
            self.assertEqual(len(self.io.clouds), 1)
            self.io.process(5.02)
        self.io.tf.lookup_transform.assert_called_with("map", "camera_init", cloud.header.stamp)
        self.assertEqual(len(self.io.clouds), 0)
        self.assertAlmostEqual(self.io.c.terrain.z[10, 4], .18)
        self.assertAlmostEqual(self.io.c.terrain.last[10, 4], 4.95)

    def test_invalid_cloud_during_motion_is_latched(self):
        self.io.c.phase = "TRACK"
        self.io.clouds.append(message(4.95, "map", fields=[], point_step=4, is_bigendian=False))
        self.io.process(5.)
        self.assertEqual(self.io.c.phase, "FAULT")
        self.assertEqual(self.io.c.reason, "invalid_cloud")


class CaptureTests(unittest.TestCase):
    def test_preview_failure_leaves_no_partial_sample_and_allows_retry(self):
        cells = np.zeros((1, 8, 8, 7), np.uint8)
        preview = np.zeros((8, 8, 3), np.uint8)
        with TemporaryDirectory() as root:
            path = Path(root) / "sample.npz"
            with patch.object(Image.Image, "save", side_effect=OSError("disk full")):
                with self.assertRaises(OSError):
                    capture.save_sample(path, cells, {"tag": "one"}, preview)
            self.assertEqual(list(Path(root).iterdir()), [])
            capture.save_sample(path, cells, {"tag": "one"}, preview)
            with self.assertRaises(FileExistsError):
                capture.save_sample(path, cells, {"tag": "duplicate"}, preview)
            self.assertEqual(sorted(p.name for p in Path(root).iterdir()), ["sample.npz", "sample.png"])


class ManualTfTests(unittest.TestCase):
    def test_named_anchor_publishes_once_and_checks_existing_tf(self):
        node = manual_tf.ManualFieldTf.__new__(manual_tf.ManualFieldTf)
        node.current_anchor = None
        node.odom, node.base = "odom", "base_link"
        node.field = SimpleNamespace(frame="map", anchors={"start_a": (2.0, 0.0, 0.15, 0.0)})
        node.p = {"stable_window_s": 0.6, "max_pose_age_s": 0.3,
                  "max_motion_m": 0.025, "max_yaw_rad": 0.05}
        node.poses = deque((stamp, (0.5, 0.1, 0.2, 0.0)) for stamp in (4.2, 4.45, 4.7, 4.95))
        node.get_clock = Mock()
        node.get_clock.return_value.now.return_value.nanoseconds = 5 * 10**9
        node.get_logger = Mock()
        node.buffer, node.broadcaster = Mock(), Mock()
        node.buffer.can_transform.return_value = False
        node.buffer.all_frames_as_yaml.return_value = "odom: {parent: 'world'}"
        request = SimpleNamespace(anchor="start_a")
        self.assertFalse(node.calibrate(request, SimpleNamespace(success=False)).success)
        node.buffer.all_frames_as_yaml.return_value = "{}"
        self.assertTrue(node.calibrate(request, SimpleNamespace(success=False)).success)
        transform = node.broadcaster.sendTransform.call_args.args[0]
        self.assertEqual(transform.header.frame_id, "map")
        self.assertEqual(transform.child_frame_id, "odom")
        self.assertAlmostEqual(transform.transform.translation.x, 1.5)
        self.assertFalse(node.calibrate(request, SimpleNamespace(success=False)).success)
        node.broadcaster.sendTransform.assert_called_once()


class DebugViewTests(unittest.TestCase):
    def test_projection_is_compared_with_its_own_rgb_frame(self):
        same_stamp_other_camera = message(5.02, "rear")
        matched, newest = message(5.02, "front"), message(5.06, "front")
        frames = deque([matched, same_stamp_other_camera, newest])
        self.assertEqual(debug_view.paired_rgb(frames, message(5.02, "front")), (matched, True))
        self.assertEqual(debug_view.paired_rgb(frames, message(5.00, "front")), (newest, False))

    def test_layer_buttons_wrap_and_return_to_composite(self):
        node = debug_view.DebugView.__new__(debug_view.DebugView)
        node.cells = np.zeros((3, 8, 8, 7), dtype=np.uint8)
        node.layer = -1
        node.activate("lower")
        self.assertEqual(node.layer, 2)
        node.activate("higher")
        self.assertEqual(node.layer, -1)
        node.activate("higher")
        self.assertEqual(node.layer, 0)
        node.activate("layer")
        self.assertEqual(node.layer, -1)
