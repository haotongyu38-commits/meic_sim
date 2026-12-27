# -*- coding: utf-8 -*-
"""1:1 全场地（地面 + 坡道 + L1 + L2 + 入口阶梯） + 四舵轮 BR（复用 meic_livo）。

四舵轮几何与驱动复用 meic_livo/sim/ramp_mujoco.py（模块 ±0.21/±0.185、轮半径 0.065、
舵向 + 轮速两个关节、球面胎近似）。场地几何按规则：坡道 3.5m 跑 × 0.6m 升，L1 0.6m，
L2 0.9m，入口三级 0.15/0.30/0.45m。
"""
import math

import mujoco as mj
import numpy as np

try:  # 包内 import
    from .robot_profile import load_robot_profile
    from .sensor_extrinsics import load_sensor_extrinsics, camera_fovy_deg, camera_xyaxes
except ImportError:  # audit / 直接 sys.path
    from robot_profile import load_robot_profile
    from sensor_extrinsics import load_sensor_extrinsics, camera_fovy_deg, camera_xyaxes

PROFILE = load_robot_profile()
SENSORS = load_sensor_extrinsics()
MODULES = PROFILE.modules
RADIUS = PROFILE.wheel_radius
RUN, RISE = 3.5, 0.6
ANGLE = math.atan2(RISE, RUN)
DT = 0.0025


def _box(name, pos, size, angle=0.0, rgba="0.5 0.5 0.55 1"):
    return (f'<geom name="{name}" type="box" pos="{pos[0]} {pos[1]} {pos[2]}" '
            f'size="{size[0]} {size[1]} {size[2]}" euler="0 {-angle} 0" '
            f'group="0" friction="0.82 0.001 0.0001" rgba="{rgba}"/>')


def scene(profile=None, extrinsics=None):
    """全场地：地面 + 坡道 + L1 平台 + L2 平台 + 三级入口阶梯（x 沿坡道方向）。"""
    p = profile or PROFILE
    ext = extrinsics or SENSORS
    modules_list = p.modules
    radius = p.wheel_radius
    imu_xyz = ext["frames"]["imu_link"]["xyz_m"]
    lidar_xyz = ext["frames"]["mid360_link"]["xyz_m"]
    d455 = ext["frames"]["d455_optical_link"]
    cam = ext["cameras"]["d455_640x480"]
    terrain = ''
    terrain += '      ' + _box('ground', (0, 0, -0.03), (20, 20, 0.03)) + '\n'
    # 坡道：x 从 0 到 3.5，z 0 -> 0.6，宽 1.0（y ∈ [-0.5, 0.5]）
    terrain += '      ' + _box('ramp', (1.75 + 0.03 * math.sin(ANGLE), 0, 0.30 - 0.03 * math.cos(ANGLE)),
                              (1.75 / math.cos(ANGLE), 0.5, 0.03), ANGLE, "0.62 0.52 0.45 1") + '\n'
    # L1 平台：顶面 0.6m，从坡道顶 x=3.5 继续到 x=6.5（中心 5.0，半长 1.5）
    terrain += '      ' + _box('l1', (5.0, 0, 0.585), (1.5, 1.5, 0.03), 0, "0.45 0.48 0.53 1") + '\n'
    # L2 平台：顶面 0.9m，架在 L1 上（中心 5.5，半长 0.75）
    terrain += '      ' + _box('l2', (5.5, 0, 0.885), (0.75, 0.75, 0.03), 0, "0.6 0.62 0.66 1") + '\n'

    modules = ""
    for i, (x, y) in enumerate(modules_list):
        modules += f"""
        <body pos="{x} {y} {radius - 0.12}">
          <joint name="steer{i}" axis="0 0 1" armature=".012" damping=".2"/>
          <inertial pos="0 0 0" mass="{p.steer_mass}" diaginertia=".002 .002 .002"/>
          <body>
            <joint name="wheel{i}" axis="0 1 0" armature=".003"/>
            <geom type="sphere" size="{radius}" mass="{p.wheel_mass}" group="1" contype="2" conaffinity="1"
                  friction="0.82 .001 .0001"/>
          </body>
        </body>"""
    actuators = "".join(
        f'\n    <position joint="steer{i}" kp="48" kv="1.9" forcerange="-6 6"/>'
        f'\n    <velocity joint="wheel{i}" kv="12" forcerange="-7 7"/>'
        for i in range(4))

    return f"""<mujoco>
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="{DT}" integrator="implicitfast"
          cone="elliptic" iterations="40" noslip_iterations="4"/>
  <default><geom solref=".008 1" solimp=".95 .99 .001" condim="3"/></default>
  <visual>
    <global offwidth="960" offheight="720"/>
    <headlight active="1" ambient="0.35 0.35 0.35" diffuse="0.75 0.75 0.75" specular="0.05 0.05 0.05"/>
  </visual>
  <worldbody>{terrain}
    <body name="base">
      <freejoint/>
      <site name="imu" pos="{imu_xyz[0]} {imu_xyz[1]} {imu_xyz[2]}" size=".01"/>
      <site name="lidar_link" pos="{lidar_xyz[0]} {lidar_xyz[1]} {lidar_xyz[2]}" size=".015"/>
      <camera name="{cam.get('mujoco_camera', 'd455_color')}" pos="{d455['xyz_m'][0]} {d455['xyz_m'][1]} {d455['xyz_m'][2]}" xyaxes="{camera_xyaxes(d455)}" fovy="{camera_fovy_deg(cam):.6f}"/>
      <geom group="1" contype="2" conaffinity="1" type="box" size="{p.base_half_size[0]} {p.base_half_size[1]} {p.base_half_size[2]}" pos="0 0 {p.base_pos_z}" mass="{p.base_mass}"/>
      {modules}
    </body>
  </worldbody>
  <actuator>{actuators}
  </actuator>
  <sensor>
    <gyro name="imu_gyro" site="imu"/>
    <accelerometer name="imu_accel" site="imu"/>
  </sensor>
</mujoco>"""


def drive(data, command, profile=None):
    """四舵轮速度伺服（复用 meic_livo ramp_mujoco 的 swerve IK）。command=(vx,vy,wz)。"""
    vx, vy, wz = command
    from meic_livo.calibration import wrap
    modules_list = profile.modules if profile is not None else MODULES
    radius = profile.wheel_radius if profile is not None else RADIUS
    for i, (x, y) in enumerate(modules_list):
        u, v = vx - wz * y, vy + wz * x
        actual = data.qpos[7 + 2 * i]
        if math.hypot(u, v) > .003:
            error = wrap(math.atan2(v, u) - actual)
            if abs(error) > math.pi / 2:
                error -= math.copysign(math.pi, error)
            data.ctrl[2 * i] = actual + error
        data.ctrl[2 * i + 1] = (u * math.cos(actual) + v * math.sin(actual)) / radius


def spawn_at_ramp_bottom(data, profile=None):
    p = profile or PROFILE
    data.qpos[:7] = [-0.5, 0.0, float(p.base_z), 1, 0, 0, 0]  # 坡底，朝 +x（参数化起点锚点）


def main():
    model = mj.MjModel.from_xml_string(scene())
    data = mj.MjData(model)
    spawn_at_ramp_bottom(data)
    mj.mj_step(model, data, nstep=200)  # 静置落稳
    for k in range(round(20 / DT)):
        drive(data, (0.32, 0.0, 0.0))
        mj.mj_step(model, data)
        if k % 2000 == 0:
            print(f"t={k*DT:.1f}s x={data.qpos[0]:.3f} z={data.qpos[2]:.3f}")
    print(f"final x={data.qpos[0]:.3f} z={data.qpos[2]:.3f}")


if __name__ == "__main__":
    main()
