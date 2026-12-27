#!/usr/bin/env python3
"""Two-Go2 MuJoCo simulator with a small UDP ROS2 bridge protocol."""

from __future__ import annotations

import base64
import io
import json
import socket
import threading
import time
from contextlib import nullcontext
from pathlib import Path
import os

import mujoco
import mujoco.viewer
import numpy as np
from PIL import Image

try:
    import onnxruntime as ort
except ImportError:
    ort = None

try:
    # Same native GPU ray tracer used by ROBOCON2026.  It supplies the
    # non-repetitive MID-360 scan pattern needed by Point-LIO.
    from mujoco_lidar import MjLidarWrapper, scan_gen
except ImportError:
    MjLidarWrapper = None
    scan_gen = None

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "mujoco/nuwa_go2_field.xml"
PORT = 8765
ROBOTS = ("tr", "br")
STAND = np.array([-0.1, 0.9, -1.8, 0.1, 0.9, -1.8,
                  -0.1, 0.9, -1.8, 0.1, 0.9, -1.8], dtype=float)
# The verified ROBOCON2026 policy uses the same Go2 MJCF and is stable with
# its 48-element observation contract.  Set NUWA_POLICY to your own ONNX
# export when comparing it against this known-good baseline.
REFERENCE_POLICY = Path("/home/yht/ROBOCON2026/src/robots/onnx/go2_policy.onnx")
TRAINED_POLICY = ROOT / "third_party/unitree_rl_mjlab/logs/rsl_rl/go2_velocity/2026-10-07_23-01-53_rough_stairs_slope/policy.onnx"
# The ROBOCON policy matches this simulator's 48-D deployment interface and
# is the stable default.  The 234-D rough-terrain export is available through
# NUWA_POLICY, but requires its exact mjlab observation/normalization wrapper.
POLICY = Path(os.environ.get("NUWA_POLICY", str(REFERENCE_POLICY)))


def gait_targets(phase: float, cmd: np.ndarray) -> np.ndarray:
    vx, vy, wz = map(float, cmd)
    if np.linalg.norm(cmd) < 1e-3:
        return STAND.copy()
    result = []
    for i, offset in enumerate((0.0, np.pi, np.pi, 0.0)):
        s = np.sin(phase + offset)
        lift = max(0.0, s) * 0.10
        stride = 0.18 * vx * s
        result.extend([
            STAND[3 * i] + 0.18 * vy + (0.10 if i % 2 else -0.10) * wz,
            STAND[3 * i + 1] - 0.32 * stride + lift,
            STAND[3 * i + 2] + 0.50 * stride - 0.12 * lift,
        ])
    return np.asarray(result)


def quat_to_rotmat(quat: np.ndarray) -> np.ndarray:
    """MuJoCo free-joint quaternion (w, x, y, z) to body-to-world rotation."""
    w, x, y, z = np.asarray(quat, dtype=float)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class Simulator:
    def __init__(self):
        self.model = mujoco.MjModel.from_xml_path(str(SCENE))
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        self.cmd = {name: np.zeros(3, dtype=float) for name in ROBOTS}
        self.last_cmd_time = {name: time.monotonic() for name in ROBOTS}
        self.lock = threading.Lock()
        self.phase = {name: 0.0 for name in ROBOTS}
        self.policy = {}
        self.policy_spec = {}
        self.action_scale = {name: 0.25 for name in ROBOTS}
        self.last_action = {name: np.zeros(12, dtype=np.float32) for name in ROBOTS}
        self.policy_clock = {name: 0.0 for name in ROBOTS}
        if ort is not None and POLICY.exists():
            for name in ROBOTS:
                self.policy[name] = ort.InferenceSession(
                    str(POLICY), providers=["CPUExecutionProvider"]
                )
                session = self.policy[name]
                self.policy_spec[name] = (
                    int(session.get_inputs()[0].shape[1]),
                    session.get_outputs()[0].name,
                )
            print(f"Loaded Go2 policy: {POLICY} (obs={self.policy_spec['tr'][0]})", flush=True)
        else:
            print("WARNING: trained policy unavailable; using fallback gait", flush=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)
        self.sock.bind(("127.0.0.1", PORT))
        self.sock.settimeout(0.05)
        # Both processes are local.  Do not depend on a one-shot UDP hello
        # arriving before the first state packet.
        self.peer = ("127.0.0.1", 8766)
        self.stop = threading.Event()
        self.joint_qpos = {}
        self.free_qpos = {}
        for name in ROBOTS:
            free_id = self.model.joint(f"{name}_floating_base_joint").id
            self.free_qpos[name] = int(self.model.jnt_qposadr[free_id])
            self.joint_qpos[name] = [
                int(self.model.jnt_qposadr[self.model.joint(f"{name}_{joint}").id])
                for joint in (
                    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
                    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
                    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
                )
            ]
        self.receiver = threading.Thread(target=self._receive, daemon=True)
        # Sensor work must not run in the physics/render loop. A separate
        # MuJoCo data object lets ray casting and camera rendering proceed
        # without touching the live physics state.
        self.sensor_lock = threading.Lock()
        self.sensor_data = mujoco.MjData(self.model)
        self.sensor_qpos = self.data.qpos.copy()
        self.sensor_qvel = self.data.qvel.copy()
        self.sensor_time = float(self.data.time)
        self.sensor_scans = {name: [] for name in ROBOTS}
        self.sensor_scan_time = {name: float(self.data.time) for name in ROBOTS}
        self.sensor_images = {}
        self.sensor_thread = threading.Thread(target=self._sensor_loop, daemon=True)
        self.livox_generator = None
        self.native_lidar = None
        self.br_native_lidar = None
        self.livox_stride = 4
        native_lidar_enabled = os.environ.get("NUWA_NATIVE_LIDAR", "1").lower() not in ("0", "false", "no")
        if native_lidar_enabled and MjLidarWrapper is not None and scan_gen is not None:
            self.livox_generator = scan_gen.LivoxGenerator("mid360")
            # Full native MID-360 pattern.  It is binary-chunked below, so it
            # no longer risks UDP overflow and provides enough returns from
            # the large open competition field for Point-LIO to map.
            theta, phi = self.livox_generator.sample_ray_angles()
            geomgroup = np.ones((mujoco.mjNGROUP,), dtype=np.ubyte)
            geomgroup[3:] = 0
            self.native_lidar = MjLidarWrapper(
                # CPU backend is the same ROBOCON2026 scanner and uses
                # MuJoCo's vectorised mj_multiRay. It works on machines where
                # the NVIDIA/Taichi CUDA device is unavailable.
                self.model, site_name="tr_lidar", backend="cpu",
                args={"bodyexclude": self.model.body("tr_base_link").id,
                      "geomgroup": geomgroup},
            )
            # BR 同样挂一台 MID360（相机-雷达-惯性融合 FAST-LIVO 需要同一台车三传感器）。
            self.br_native_lidar = MjLidarWrapper(
                self.model, site_name="br_lidar", backend="cpu",
                args={"bodyexclude": self.model.body("br_base_link").id,
                      "geomgroup": geomgroup},
            )
            self.livox_rays = (np.ascontiguousarray(theta, dtype=np.float32),
                               np.ascontiguousarray(phi, dtype=np.float32))
            print(
                "Using ROBOCON2026 native MID-360 LiDAR: "
                f"{len(self.livox_rays[0][::self.livox_stride])} rays/frame",
                flush=True,
            )
        else:
            print("WARNING: mujoco_lidar unavailable; using compatibility ray scanner", flush=True)

    def _sensor_loop(self):
        next_tick = time.monotonic()
        while not self.stop.is_set():
            with self.sensor_lock:
                self.sensor_data.qpos[:] = self.sensor_qpos
                self.sensor_data.qvel[:] = self.sensor_qvel
                self.sensor_data.time = self.sensor_time
            mujoco.mj_forward(self.model, self.sensor_data)
            scans = {name: self._lidar(name, self.sensor_data) for name in ROBOTS}
            # A camera OpenGL failure must not terminate this worker: LiDAR
            # and IMU are still usable for FAST-LIO and navigation.
            try:
                image = "" if os.environ.get("NUWA_SKIP_CAMERA", "0").lower() in ("1", "true", "yes") else self._camera("br", self.sensor_data)
            except Exception as exc:
                image = ""
                if not getattr(self, "camera_error_logged", False):
                    print(f"WARNING: camera renderer unavailable; LiDAR kept alive: {exc}", flush=True)
                    self.camera_error_logged = True
            with self.sensor_lock:
                self.sensor_scans = scans
                self.sensor_scan_time = {
                    name: float(self.sensor_data.time) for name in ROBOTS
                }
                self.sensor_images["br"] = image
            next_tick += 0.05  # 20 Hz sensor worker
            time.sleep(max(0.0, next_tick - time.monotonic()))

    def _receive(self):
        while not self.stop.is_set():
            try:
                raw, peer = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            try:
                msg = json.loads(raw.decode())
                self.peer = peer
                if msg.get("type") == "cmd_vel" and msg.get("robot") in ROBOTS:
                    with self.lock:
                        self.cmd[msg["robot"]] = np.asarray(msg["cmd"], dtype=float)
                        self.last_cmd_time[msg["robot"]] = time.monotonic()
            except (ValueError, KeyError, TypeError):
                continue

    def _update_robot(self, name: str, dt: float):
        q = self.free_qpos[name]
        with self.lock:
            cmd = self.cmd[name].copy()
            # Never keep walking after the keyboard node exits or loses focus.
            if time.monotonic() - self.last_cmd_time[name] > 0.45:
                cmd[:] = 0.0
                self.cmd[name][:] = 0.0
        # The exported RL controller moves the free base via foot contact.
        # Only the no-policy fallback is allowed to kinematically translate
        # the root; doing so with the policy made the dog look like a cart.
        if name not in self.policy:
            yaw = float(np.arctan2(2 * self.data.qpos[q + 3] * self.data.qpos[q + 6],
                                   1 - 2 * (self.data.qpos[q + 5] ** 2 + self.data.qpos[q + 6] ** 2)))
            self.data.qpos[q] += (cmd[0] * np.cos(yaw) - cmd[1] * np.sin(yaw)) * dt
            self.data.qpos[q + 1] += (cmd[0] * np.sin(yaw) + cmd[1] * np.cos(yaw)) * dt
            yaw += cmd[2] * dt
            self.data.qpos[q + 3:q + 7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
        self.phase[name] = (self.phase[name] + dt * (2 * np.pi / 0.6)) % (2 * np.pi)
        offset = 0 if name == "tr" else 12
        if name in self.policy:
            self.policy_clock[name] += dt
            if self.policy_clock[name] >= 0.02:
                self.policy_clock[name] = 0.0
                qpos = self.data.qpos[self.joint_qpos[name]].astype(np.float32)
                # qvel addresses follow the joint's velocity addresses, not
                # qpos addresses; collect them explicitly from the model.
                qvel = np.asarray([
                    self.data.qvel[self.model.jnt_dofadr[self.model.joint(f"{name}_{joint}").id]]
                    for joint in (
                        "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
                        "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                        "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
                        "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
                    )
                ], dtype=np.float32)
                dof = int(self.model.jnt_dofadr[self.model.joint(f"{name}_floating_base_joint").id])
                rotation = quat_to_rotmat(self.data.qpos[q + 3:q + 7])
                body_gyro = (rotation.T @ self.data.qvel[dof + 3:dof + 6]).astype(np.float32)
                projected_gravity = (rotation.T @ np.array([0.0, 0.0, -1.0])).astype(np.float32)
                obs_size, output_name = self.policy_spec[name]
                if obs_size == 48:
                    # Exact observation ordering from ROBOCON2026's
                    # play_go2_ros2.py.  This is deliberately separate from
                    # the 234-D rough-terrain training policy below.
                    linvel = np.asarray(self.data.sensor(f"{name}_imu_lin_vel").data, dtype=np.float32)
                    # ROBOCON2026's Go2 policy is non-holonomic: its own
                    # deployment pins lateral velocity to zero. Feeding
                    # linear.y made the learned gait walk diagonally instead
                    # of first turning toward a goal.
                    policy_cmd = np.array([cmd[0], 0.0, cmd[2]], dtype=np.float32)
                    obs = np.concatenate([
                        linvel, body_gyro, projected_gravity,
                        qpos - STAND.astype(np.float32), qvel,
                        self.last_action[name], policy_cmd,
                    ])
                    action_scale = 0.5
                elif obs_size == 234:
                    obs = np.concatenate([
                        body_gyro,
                        projected_gravity,
                        cmd.astype(np.float32),
                        (np.zeros(2, dtype=np.float32) if np.linalg.norm(cmd) < 0.1 else
                         np.array([np.sin(self.phase[name]), np.cos(self.phase[name])], dtype=np.float32)),
                        qpos - STAND.astype(np.float32), qvel,
                        self.last_action[name], np.zeros(187, dtype=np.float32),
                    ])
                    action_scale = 0.25
                else:
                    raise RuntimeError(f"Unsupported Go2 ONNX observation size: {obs_size}")
                action = self.policy[name].run([output_name], {"obs": obs[None, :]})[0][0]
                self.last_action[name] = np.clip(action, -1.0, 1.0).astype(np.float32)
                self.action_scale[name] = action_scale
            self.data.ctrl[offset:offset + 12] = STAND + self.action_scale[name] * self.last_action[name]
        else:
            self.data.ctrl[offset:offset + 12] = gait_targets(self.phase[name], cmd)

    def _lidar(self, name: str, sensor_data=None) -> np.ndarray:
        if sensor_data is None:
            sensor_data = self.data
        native = self.native_lidar if name == "tr" else self.br_native_lidar
        if native is not None and self.livox_generator is not None:
            theta, phi = self.livox_generator.sample_ray_angles()
            # A full 24k-ray frame becomes roughly 0.8 MB after JSON/base64
            # chunking and can overrun the local UDP receive queue. Uniformly
            # retain the native pattern across the full FOV; 6k rays at 10 Hz
            # is denser than FAST-LIO2 needs and is delivered losslessly.
            theta = theta[::self.livox_stride]
            phi = phi[::self.livox_stride]
            native.trace_rays(sensor_data,
                              np.ascontiguousarray(theta, dtype=np.float32),
                              np.ascontiguousarray(phi, dtype=np.float32))
            points = native.get_hit_points()
            points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
            # Preserve the native MID-360 ray order. This simulator traces a
            # complete scan against one frozen MjData pose; it does not trace
            # successive rays against historical poses. Therefore every hit
            # has the same acquisition time. Inventing a 50 ms sweep here
            # makes Point-LIO deskew an already rigid snapshot and creates a
            # positive-feedback drift even while the robot is stationary.
            if points.size:
                distances = np.linalg.norm(points, axis=1)
                keep = (distances >= 0.35) & (distances <= 30.0)
                points = points[keep]
            # A zero offset is the physically correct timestamp for this
            # snapshot ray caster. Real per-point offsets can only be enabled
            # after ray casting is changed to use a pose history.
            offset_ns = np.zeros(len(points), dtype=np.float32)
            # MID-360 is a non-repetitive Livox scanner.  Point-LIO only
            # needs a valid line in [0, N_SCANS) for this path; line 0 is
            # correct for the serial packet stream and avoids fake rings.
            metadata = np.column_stack((
                points,
                offset_ns,
                np.zeros(len(points), dtype=np.float32),
                np.zeros(len(points), dtype=np.float32),
            ))
            return np.asarray(metadata, dtype=np.float32).reshape(-1, 6)
        q = self.free_qpos[name]
        origin = sensor_data.qpos[q:q + 3].copy() + np.array([0.22, 0.0, 0.36])
        yaw = float(np.arctan2(2 * sensor_data.qpos[q + 3] * sensor_data.qpos[q + 6],
                               1 - 2 * (sensor_data.qpos[q + 5] ** 2 + sensor_data.qpos[q + 6] ** 2)))
        group = np.ones(6, dtype=np.uint8)
        points = []
        # PB2025's simulated Mid-360 path is converted to a Livox-style
        # message. Four vertical lines and 720 azimuth samples give Point-LIO
        # enough geometry to estimate motion, instead of only a thin ring of
        # a few visible points. 360 x 4 also keeps the JSON UDP state packet
        # below the local datagram limit.
        vertical = np.deg2rad((-12.0, -4.0, 4.0, 12.0))
        for azimuth_index, angle in enumerate(np.linspace(-np.pi, np.pi, 360, endpoint=False)):
            for line_index, elevation in enumerate(vertical):
                a = angle + yaw
                direction = np.array([
                    np.cos(elevation) * np.cos(a),
                    np.cos(elevation) * np.sin(a),
                    np.sin(elevation),
                ])
                geomid = np.zeros(1, dtype=np.int32)
                distance = mujoco.mj_ray(
                    self.model, sensor_data, origin, direction, group, 1, -1, geomid
                )
                if distance > 0:
                    hit = origin + distance * direction
                    # PointCloud2 is published in <robot>/lidar, so keep
                    # points in the local lidar frame. Publishing world
                    # coordinates with a lidar frame applies the robot pose a
                    # second time in RViz and Point-LIO.
                    delta = hit - origin
                    points.append([
                        float(delta[0] * np.cos(yaw) + delta[1] * np.sin(yaw)),
                        float(-delta[0] * np.sin(yaw) + delta[1] * np.cos(yaw)),
                        float(delta[2]),
                        # The compatibility scanner also casts one rigid
                        # snapshot, so all points share the frame timestamp.
                        0.0,
                        float(line_index),
                        0.0,
                    ])
        return np.asarray(points, dtype=np.float32).reshape(-1, 6)

    def _camera(self, name: str, sensor_data=None) -> str:
        if sensor_data is None:
            sensor_data = self.data
        # Keep one complete image datagram below the UDP limit.  Rendering and
        # JPEG compression happen only in the sensor worker; the physics/UI
        # thread merely sends its cached result.
        # 480x360 is sufficient for AprilTag decoding and keeps the renderer
        # below the 20 Hz sensor budget on a laptop GPU/CPU.
        for width, height, quality in ((480, 360, 82), (320, 240, 70)):
            renderer = mujoco.Renderer(self.model, height=height, width=width)
            renderer.update_scene(sensor_data, camera=f"{name}_camera")
            image = Image.fromarray(renderer.render(), mode="RGB")
            renderer.close()
            buffer = io.BytesIO()
            image.save(buffer, format="JPEG", quality=quality, optimize=True)
            encoded = base64.b64encode(buffer.getvalue()).decode()
            if len(encoded) <= 42000:
                return encoded
        # A plain scene can always reach this fallback; keeping it explicit
        # makes a transient complex frame unable to break the UDP bridge.
        return encoded

    def packet(self, stamp: float):
        robots = {}
        for name in ROBOTS:
            q = self.free_qpos[name]
            # Use MuJoCo's actual site-mounted IMU sensors. Computing an IMU
            # from the floating-base qacc injects contact-constraint impulses
            # and ignores the IMU lever arm; LIO then diverges as soon as the
            # quadruped walks. These sensors report proper acceleration and
            # angular velocity directly in the IMU site's local frame.
            angular_velocity = np.asarray(
                self.data.sensor(f"{name}_imu_ang_vel").data, dtype=np.float64
            ).copy()
            linear_acceleration = np.asarray(
                self.data.sensor(f"{name}_imu_lin_acc").data, dtype=np.float64
            ).copy()
            robots[name] = {
                "position": self.data.qpos[q:q + 3].tolist(),
                "orientation": self.data.qpos[q + 3:q + 7].tolist(),
                "joints": self.data.qpos[self.joint_qpos[name]].tolist(),
                "linear_acceleration": linear_acceleration.tolist(),
                "angular_velocity": angular_velocity.tolist(),
            }
        return {"type": "state", "stamp": stamp, "robots": robots}

    def scan_packets(self, name: str):
        """Binary-chunk a dense cloud; UDP datagrams may not exceed 64 KiB."""
        with self.sensor_lock:
            points = list(self.sensor_scans.get(name, []))
            scan_time = float(self.sensor_scan_time.get(name, self.data.time))
        # x/y/z + Livox offset_time(ns)/line/tag.  Sending binary chunks
        # keeps the dense native scan below the UDP datagram limit.
        raw = np.asarray(points, dtype=np.float32).reshape(-1, 6).tobytes()
        # Base64 turns 12 kB raw into 16 kB JSON payload, safely below the
        # limit and far more efficient than thousands of JSON float strings.
        chunk_size = 12000
        total = max(1, (len(raw) + chunk_size - 1) // chunk_size)
        frame = int(scan_time * 1000)
        stamp = self.ros_time_origin + scan_time
        return [
            {"type": "scan_chunk", "robot": name, "frame": frame,
             "stamp": stamp, "part": index, "total": total,
             "data": base64.b64encode(raw[index * chunk_size:(index + 1) * chunk_size]).decode()}
            for index in range(total)
        ]

    def image_packet(self, name: str):
        """Send camera data separately so the state UDP packet stays small."""
        with self.sensor_lock:
            encoded = self.sensor_images.get(name, "")
        return {"type": "image", "robot": name, "image_jpeg": encoded}

    def _send(self, packet):
        try:
            self.sock.sendto(json.dumps(packet, separators=(",", ":")).encode(), self.peer)
        except OSError as exc:
            print(f"MuJoCo UDP send failed: {exc}", flush=True)

    def run(self):
        self.receiver.start()
        self.sensor_thread.start()
        print(f"Nuwa MuJoCo two-Go2 simulator UDP 127.0.0.1:{PORT}")
        # NUWA_HEADLESS=1 keeps physics and all sensors running without a
        # GLFW window, which is useful when RViz is the only GUI or GLX is
        # unavailable.
        headless = os.environ.get("NUWA_HEADLESS", "0").lower() in ("1", "true", "yes")
        viewer_context = nullcontext(None) if headless else mujoco.viewer.launch_passive(self.model, self.data)
        with viewer_context as viewer:
            if viewer is not None:
                viewer.cam.lookat[:] = [0.0, -2.0, 0.3]
                viewer.cam.distance = 9.0
            last_wall = time.monotonic()
            accumulator = 0.0
            physics_step = float(self.model.opt.timestep)
            # Keep ROS-compatible epoch timestamps, but derive every sensor
            # timestamp from MuJoCo simulation time.  This is the same clock
            # for IMU and LiDAR even if rendering temporarily stalls.
            self.ros_time_origin = time.time() - float(self.data.time)
            last_state_sim = float(self.data.time)
            last_scan_sim = float(self.data.time)
            last_image_sim = float(self.data.time)
            # Let the free-base Go2 settle onto the floor before Point-LIO
            # receives its first map frame. Offline measurement shows the
            # initial drop is about 2.3 cm, while settled jitter is sub-mm.
            lidar_ready_sim = float(self.data.time) + 3.0
            while (viewer is None or viewer.is_running()) and not self.stop.is_set():
                now_wall = time.monotonic()
                # Bound a debugger/window-drag pause instead of asking the
                # estimator to consume a huge burst of stale dynamics.
                accumulator += min(now_wall - last_wall, 0.05)
                last_wall = now_wall
                substeps = 0
                while accumulator >= physics_step and substeps < 25:
                    for name in ROBOTS:
                        self._update_robot(name, physics_step)
                    root_poses = {
                        name: self.data.qpos[self.free_qpos[name]:self.free_qpos[name] + 7].copy()
                        for name in ROBOTS
                    }
                    mujoco.mj_step(self.model, self.data)
                    # With the trained policy the free base remains dynamic;
                    # only the no-policy fallback uses a kinematic root.
                    if not self.policy:
                        for name in ROBOTS:
                            q = self.free_qpos[name]
                            self.data.qpos[q:q + 7] = root_poses[name]
                            self.data.qvel[q:q + 6] = 0.0
                    sim_now = float(self.data.time)
                    if self.peer and sim_now - last_state_sim >= 0.005 - 1e-9:
                        self._send(self.packet(self.ros_time_origin + sim_now))
                        last_state_sim = sim_now
                    accumulator -= physics_step
                    substeps += 1
                with self.sensor_lock:
                    self.sensor_qpos[:] = self.data.qpos
                    self.sensor_qvel[:] = self.data.qvel
                    self.sensor_time = float(self.data.time)
                sim_now = float(self.data.time)
                if (self.peer and sim_now >= lidar_ready_sim and
                        sim_now - last_scan_sim >= 0.10 - 1e-9):
                    for name in ROBOTS:
                        for packet in self.scan_packets(name):
                            self._send(packet)
                    last_scan_sim = sim_now
                if self.peer and sim_now - last_image_sim >= 0.05 - 1e-9:
                    with self.sensor_lock:
                        image = self.sensor_images.get("br", "")
                    if image:
                        self._send({"type": "image", "robot": "br", "image_jpeg": image})
                    last_image_sim = sim_now
                if viewer is not None:
                    viewer.sync()
                # Avoid monopolising a CPU core while preserving the 2 ms
                # fixed-step accumulator above.
                time.sleep(0.0005)
        self.stop.set()
        self.sock.close()


if __name__ == "__main__":
    Simulator().run()
