# -*- coding: utf-8 -*-
"""压缩包原版场馆（web buildArena 资产）+ 压缩包原版四台车（红蓝 TR/BR）+ 传感器。

视觉：
- 场地、看台、贴图来自 `Nuwa-R1/src/arena.js` buildArena 的导出（101 组 mesh / 27k tris
  / 7 张原版 canvas 贴图，见 models/web_arena/arena_manifest.json）。
- 车辆来自 `vehicle.js` 的 4 个原版变体（red_TR / red_BR / blue_TR / blue_BR），
  每台 56 个颜色网格；`models/web_vehicles/<variant>/mesh_manifest.json`。
- 碰撞用 web_v4 场地的碰撞 geom（从 nuwa_go2_field.xml 剥离 visual；渲染时隐藏
  geomgroup 3）；四台车各自有 freejoint + 4 steer/4 wheel + 碰撞/执行器。
- D455 / MID360 / IMU 挂在主车上（base），全部来自同一 body 与同一 MuJoCo 时钟。
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

try:
    from .robot_profile import load_robot_profile
    from .sensor_extrinsics import load_sensor_extrinsics, camera_fovy_deg, camera_xyaxes
    from .web_arena import arena_visual_xml, collision_only_field_xml
    from .props import props_assets_and_bodies, prop_layout
    from . import br_mechanisms as mech
except ImportError:  # pragma: no cover
    from robot_profile import load_robot_profile
    from sensor_extrinsics import load_sensor_extrinsics, camera_fovy_deg, camera_xyaxes
    from web_arena import arena_visual_xml, collision_only_field_xml
    from props import props_assets_and_bodies, prop_layout
    import br_mechanisms as mech

ROOT = Path(__file__).resolve().parents[1]
FIELD_XML = ROOT / "nuwa_robotics/mujoco/nuwa_go2_field.xml"
WEB_VEHICLES = ROOT / "models/web_vehicles"
DT = 0.0025
BASE_Z = 0.121

VEHICLE_KEYS = ("red_TR", "red_BR", "blue_TR", "blue_BR")
PRIMARY = "red_BR"
# web match.js team(): red spawn x=-5.15 TR / -4.35 BR, blue +5.15 TR / +4.35 BR at z=5.15, yaw 0
# MuJoCo mapping x=x_web, y=-z_web; yaw_web=0 (facing -z) => heading +pi/2 in MuJoCo.
MATCH_START = {
    "red_TR": (-5.15, -5.15, math.pi / 2),
    "red_BR": (-4.35, -5.15, math.pi / 2),
    "blue_TR": (5.15, -5.15, math.pi / 2),
    "blue_BR": (4.35, -5.15, math.pi / 2),
}


def _load_variant(key):
    mpath = WEB_VEHICLES / key / "mesh_manifest.json"
    if not mpath.is_file():
        # fall back to old single BR manifest (kept for compatibility before 4-car export)
        return json.loads((ROOT / "models/nuwa_r1_v4/mesh_manifest.json").read_text()), "red"
    man = json.loads(mpath.read_text())
    return man, man.get("side", "red")


def _append_vehicle_assets(variant, link_keys, mesh_assets, mat_seen, mat_assets, prefix):
    man, _ = _load_variant(variant)
    visual = {}
    for link, ld in man["links"].items():
        key = "base_link" if link == "base_link" else link.replace("_link", "")
        if key not in link_keys:
            continue
        geoms = []
        for i, g in enumerate(ld["groups"]):
            mname = f"vmesh_{variant}_{key}_{i}"
            mesh_assets.append(f'<mesh name="{mname}" file="{(WEB_VEHICLES / g["mesh"]).as_posix()}" inertia="shell"/>')
            hx = g["color_hex"].lower()
            if hx not in mat_seen:
                rgb = [int(hx[j:j + 2], 16) / 255.0 for j in (0, 2, 4)]
                mat_assets.append(f'<material name="vmat_{hx}" rgba="{rgb[0]:.5f} {rgb[1]:.5f} {rgb[2]:.5f} 1"/>')
                mat_seen.add(hx)
            geoms.append(f'<geom type="mesh" mesh="{mname}" material="vmat_{hx}" contype="0" conaffinity="0" group="2" mass="0"/>')
        visual[key] = "".join(geoms)
    return visual


def module_names(profile=None):
    p = profile or load_robot_profile()
    out = []
    for x, y in p.modules:
        out.append(("front" if x > 0 else "rear") + "_" + ("left" if y > 0 else "right"))
    return out


def _spawn_quat(yaw):
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def _robot_parts(profile, extrinsics, variant, prefix, spawn, primary, mat_seen=None, mat_assets=None, *, visuals=True):
    """Return (body_xml, actuators, sensor_sites). Primary gets camera/sites/sensors."""
    p = profile
    ext = extrinsics
    names = module_names(p)
    keys = ({"base_link", "lift", "reach", "jaw_left", "jaw_right"}
            | {f"steer_{n}" for n in names} | {f"wheel_{n}" for n in names})
    mesh_assets = []
    if mat_seen is None: mat_seen = set()
    if mat_assets is None: mat_assets = []
    vis = _append_vehicle_assets(variant, keys, mesh_assets, mat_seen, mat_assets, prefix) if visuals else {}

    def nm(name):
        return f"{prefix}{name}" if prefix else name

    qw, qx, qy, qz = _spawn_quat(float(spawn[2]))
    out = [f'<body name="{nm("base")}" pos="{spawn[0]:.6f} {spawn[1]:.6f} {BASE_Z:.6f}" quat="{qw:.8f} {qx} {qy} {qz:.8f}">',
           '<freejoint/>',
           f'<geom name="{nm("base_collision")}" type="box" size="{p.base_half_size[0]:.6f} {p.base_half_size[1]:.6f} {p.base_half_size[2]:.6f}" '
           f'pos="0 0 {p.base_pos_z:.6f}" mass="{p.base_mass}" group="1" contype="2" conaffinity="1" friction="0.82 0.001 0.0001"/>',
           vis.get("base_link", "")]
    if primary:
        imu = ext["frames"]["imu_link"]["xyz_m"]
        lidar = ext["frames"]["mid360_link"]["xyz_m"]
        d455 = ext["frames"]["d455_optical_link"]
        cam = ext["cameras"]["d455_640x480"]
        out += [f'<site name="imu" pos="{imu[0]} {imu[1]} {imu[2]}" size=".01"/>',
                f'<site name="lidar_link" pos="{lidar[0]} {lidar[1]} {lidar[2]}" size=".015"/>',
                f'<camera name="{cam.get("mujoco_camera", "d455_color")}" pos="{d455["xyz_m"][0]} {d455["xyz_m"][1]} {d455["xyz_m"][2]}" '
                f'xyaxes="{camera_xyaxes(d455)}" fovy="{camera_fovy_deg(cam):.6f}"/>']
    for i, ((x, y), nmn) in enumerate(zip(p.modules, names)):
        z = p.wheel_radius - 0.12
        out += [f'<body name="{nm("module_%d" % i)}" pos="{x:.6f} {y:.6f} {z:.6f}">',
                f'<joint name="{nm("steer%d" % i)}" axis="0 0 1" armature=".012" damping=".2"/>',
                f'<inertial pos="0 0 0" mass="{p.steer_mass}" diaginertia=".002 .002 .002"/>',
                vis.get(f"steer_{nmn}", ""),
                f'<body name="{nm("wheel_%d" % i)}">',
                f'<joint name="{nm("wheel%d" % i)}" axis="0 1 0" armature=".003"/>',
                vis.get(f"wheel_{nmn}", ""),
                f'<geom name="{nm("main_tire%d" % i)}" type="sphere" size="{p.wheel_radius}" mass="{p.wheel_mass}" group="1" contype="2" conaffinity="1" '
                f'friction="0.82 .001 .0001"/>',
                '</body></body>']
    # ---- mechanism links: lift (z), reach (x), jaws (y) -----------------
    # Visuals are all exported in base axes at the web initial hand pose, so q=0
    # is exactly the original vehicle appearance.  Joint ranges are translated
    # from the zip-derived URDF values (lift .245..1.06 m hand height, reach
    # z_web -.586..-.065 => x .065..586, jaws +- .1 + 0..075).
    init = (_load_variant(variant)[0].get("init_pose") or {}) if visuals else {}
    handY = float(init.get("handY", .416 if variant.endswith("BR") else .326))
    lift_lo, lift_hi = .245 - handY, 1.06 - handY
    reach_lo, reach_hi = .065 - .168, .586 - .168
    jaw_lo, jaw_hi = -0.12, 0.075
    out += [
        f'<body name="{nm("lift_link")}" pos="0 0 0" gravcomp="1">'
        f'<joint name="{nm("lift_joint")}" type="slide" axis="0 0 1" range="{lift_lo:.4f} {lift_hi:.4f}" armature=".20" damping="2.0"/>'
        f'<inertial pos="0.06 0 0.28" mass="3.5" diaginertia=".08 .07 .05"/>'
        f'<geom name="{nm("lift_collision_l")}" type="box" size=".075 .04 .15" pos=".06 .23 .25" mass="0" group="1" contype="2" conaffinity="1" friction=".5 .005 .0001"/>'
        f'<geom name="{nm("lift_collision_r")}" type="box" size=".075 .04 .15" pos=".06 -.23 .25" mass="0" group="1" contype="2" conaffinity="1" friction=".5 .005 .0001"/>'
        + vis.get("lift", "") +
        f'<body name="{nm("reach_link")}" pos="0 0 0" gravcomp="1">'
        f'<joint name="{nm("reach_joint")}" type="slide" axis="1 0 0" range="{reach_lo:.4f} {reach_hi:.4f}" armature=".12" damping="1.5"/>'
        f'<inertial pos="0.17 0 0.32" mass="1.2" diaginertia=".015 .015 .01"/>'
        f'<geom name="{nm("reach_collision_l")}" type="box" size=".06 .045 .055" pos=".17 .24 .315" mass="0" group="1" contype="2" conaffinity="1" friction=".5 .005 .0001"/>'
        f'<geom name="{nm("reach_collision_r")}" type="box" size=".06 .045 .055" pos=".17 -.24 .315" mass="0" group="1" contype="2" conaffinity="1" friction=".5 .005 .0001"/>' 
        + vis.get("reach", "") +
        f'<body name="{nm("wrist_link")}" pos=".17 0 .295" gravcomp="1">'
        f'<joint name="{nm("wrist_joint")}" type="hinge" axis="1 0 0" range="{-mech.WRIST_LIMIT_RAD} {mech.WRIST_LIMIT_RAD}" armature=".05" damping=".6"/>'
        f'<inertial pos="0 0 0" mass="{mech.WRIST_MASS_KG}" diaginertia=".0006 .0006 .0006"/>'
        f'<body name="{nm("jaw_left_link")}" pos="-.17 0 -.295" gravcomp="1">'
        f'<joint name="{nm("jaw_left_joint")}" type="slide" axis="0 1 0" range="{jaw_lo:.4f} {jaw_hi:.4f}" armature=".03" damping=".4"/>'
        f'<inertial pos="0.17 0.23 0.30" mass=".35" diaginertia=".001 .001 .001"/>'
        f'<geom name="{nm("jaw_left_collision")}" type="box" size=".075 .05 .045" pos=".17 .238 .295" mass="0" group="1" contype="2" conaffinity="1" friction="1.5 .005 .0001"/>'
        + vis.get("jaw_left", "") + '</body>'
        f'<body name="{nm("jaw_right_link")}" pos="-.17 0 -.295" gravcomp="1">'
        f'<joint name="{nm("jaw_right_joint")}" type="slide" axis="0 -1 0" range="{jaw_lo:.4f} {jaw_hi:.4f}" armature=".03" damping=".4"/>'
        f'<inertial pos="0.17 -0.23 0.30" mass=".35" diaginertia=".001 .001 .001"/>'
        f'<geom name="{nm("jaw_right_collision")}" type="box" size=".075 .05 .045" pos=".17 -.238 .295" mass="0" group="1" contype="2" conaffinity="1" friction="1.5 .005 .0001"/>'
        + vis.get("jaw_right", "") + '</body>'
        '</body>'
        '</body>'
    ]
    out.append('</body>')   # closes lift_link
    # ---- center screw-lift pair (left/right) for stair climbing -------------
    # q=0 retracted: two middle wheels (left/right) sit above ground; slide q
    # extends them down; when they press on the stair/ground they lift the
    # chassis.  Driven/rolling wheels, true contacts; no virtual qfrc lift.
    for cs, cy in (("left", mech.SCREW_HALF_TRACK_M), ("right", -mech.SCREW_HALF_TRACK_M)):
        out.append(
            f'<body name="{nm("climb_" + cs + "_link")}" pos="{mech.SCREW_X_M} {cy:.3f} {mech.SCREW_RETRACTED_Z_M}">'
            f'<joint name="{nm("climb_" + cs + "_joint")}" type="slide" axis="0 0 -1" range="0 {mech.SCREW_TRAVEL_M}" armature=".15" damping="4.0"/>'
            f'<inertial pos="0 0 0" mass="{mech.SCREW_CARRIAGE_MASS_KG}" diaginertia=".001 .001 .001"/>'
            f'<body name="{nm("climb_" + cs + "_wheel_link")}">'
            f'<joint name="{nm("climb_" + cs + "_wheel_joint")}" type="hinge" axis="0 1 0" armature=".02" damping=".05"/>'
            f'<geom name="{nm("climb_" + cs + "_tire")}" type="cylinder" size="{mech.AUX_WHEEL_RADIUS_M} {mech.AUX_WHEEL_WIDTH_M/2}" euler="1.5707963267948966 0 0" mass="{mech.AUX_WHEEL_MASS_KG}" group="2" contype="2" conaffinity="1" friction="1.2 .005 .0001" rgba=".18 .18 .20 1"/>'
            f'<geom name="{nm("climb_" + cs + "_hub")}" type="cylinder" size=".03 .036" euler="1.5707963267948966 0 0" mass="0" group="2" contype="0" conaffinity="0" rgba=".78 .78 .80 1"/>'
            '</body></body>')
    out.append('</body>')   # closes base
    acts = "".join(
        f'<position joint="{nm("steer%d" % i)}" kp="48" kv="1.9" forcerange="-6 6"/>'
        f'<velocity joint="{nm("wheel%d" % i)}" kv="12" forcerange="-7 7"/>' for i in range(4))
    acts += (f'<position joint="{nm("lift_joint")}" kp="900" kv="60" forcerange="-120 120"/>'
             f'<position joint="{nm("reach_joint")}" kp="700" kv="40" forcerange="-80 80"/>'
             f'<position joint="{nm("wrist_joint")}" kp="180" kv="12" forcerange="{-mech.WRIST_EFFORT_NM} {mech.WRIST_EFFORT_NM}"/>'
             f'<position joint="{nm("jaw_left_joint")}" kp="600" kv="30" forcerange="-60 60"/>'
             f'<position joint="{nm("jaw_right_joint")}" kp="600" kv="30" forcerange="-60 60"/>')
    acts += ''.join(
        f'<position joint="{nm("climb_" + cs + "_joint")}" kp="1500" kv="80" forcerange="{-mech.SCREW_EFFORT_N} {mech.SCREW_EFFORT_N}"/>'
        f'<velocity joint="{nm("climb_" + cs + "_wheel_joint")}" kv="8" forcerange="{-mech.AUX_WHEEL_EFFORT_NM} {mech.AUX_WHEEL_EFFORT_NM}"/>'
        for cs in ("left", "right"))
    return "".join(out), acts, "".join(mesh_assets), "".join(mat_assets)


def scene(profile=None, extrinsics=None, spawn=(0.0, 0.0, math.pi / 2),
          all_vehicles: bool = True, primary: str = PRIMARY, with_props: bool = True, *, visuals=True):
    """Build the MuJoCo web-arena scene. If all_vehicles, four vehicles are added;
    `spawn` is the pose of the primary red BR; other vehicles default to match starts."""
    p = profile or load_robot_profile()
    ext = extrinsics or load_sensor_extrinsics()
    arena_assets, arena_vis, _stats = arena_visual_xml() if visuals else ("", "", {})
    collision = collision_only_field_xml()

    mesh_assets, mat_assets = [], []
    mat_seen = set()
    bodies, acts = [], []
    order = [primary] + ([k for k in VEHICLE_KEYS if k != primary] if all_vehicles else [])
    for vi, variant in enumerate(order):
        is_primary = (vi == 0)
        prefix = "" if is_primary else variant + "_"
        if is_primary:
            sp = spawn
        else:
            sp = MATCH_START.get(variant, (0.0, 0.0, math.pi / 2))
        b, a, m, mt = _robot_parts(p, ext, variant, prefix, sp, is_primary, mat_seen, mat_assets, visuals=visuals)
        bodies.append(b); acts.append(a)
        mesh_assets.append(m)

    prop_mesh_assets, prop_mat_assets, prop_bodies, nprops = (props_assets_and_bodies() if with_props else ("", "", "", 0))
    grasp_eq = ""
    sensor = '<sensor><gyro name="imu_gyro" site="imu"/><accelerometer name="imu_accel" site="imu"/></sensor>'
    # arena textures/materials/meshes then vehicle meshes/materials then props
    assets = arena_assets + "".join(mesh_assets) + "".join(mat_assets) + prop_mesh_assets + prop_mat_assets
    return f"""<mujoco>
  <compiler angle="radian"/>
  <option gravity="0 0 -9.81" timestep="{DT}" integrator="implicitfast" cone="elliptic" iterations="40" noslip_iterations="4"/>
  <default><geom solref=".008 1" solimp=".95 .99 .001" condim="3"/></default>
  <visual>
    <global offwidth="1440" offheight="900"/>
    <headlight active="1" ambient="0.25 0.25 0.25" diffuse="0.35 0.35 0.35" specular="0.03 0.03 0.03"/>
  </visual>
  <asset>{assets}</asset>
  <worldbody>
    {arena_vis}
    {collision}
    {''.join(bodies)}
    {prop_bodies}
    <light name="web_key" directional="true" dir="0.45 -0.65 -0.62" diffuse="0.60 0.57 0.51" specular="0.05 0.05 0.05"/>
    <light name="web_rim" directional="true" dir="-0.4 -0.4 -0.7" diffuse="0.20 0.24 0.30"/>
  </worldbody>
  <equality>{grasp_eq}</equality>
  <actuator>{''.join(acts)}</actuator>
  {sensor}
</mujoco>"""


def load_scene_model(profile=None, extrinsics=None, spawn=(0.0, 0.0, math.pi / 2),
                     all_vehicles: bool = True, primary: str = PRIMARY, with_props: bool = True, *, visuals=True):
    import mujoco as mj
    return mj.MjModel.from_xml_string(scene(profile, extrinsics, spawn, all_vehicles, primary, with_props, visuals=visuals))


def spawn_base(data, x, y, z, yaw, qpos_offset: int = 0):
    """Set a vehicle's free-joint qpos (primary has offset 0; subsequent vehicles +15 each)."""
    data.qpos[qpos_offset:qpos_offset + 3] = [x, y, z]
    data.qpos[qpos_offset + 3:qpos_offset + 7] = _spawn_quat(yaw)


def scene_option(show_collision: bool = False):
    """MjvOption hiding arena collision group 3 from rendered pixels."""
    import mujoco as mj
    opt = mj.MjvOption()
    opt.geomgroup[3] = 1 if show_collision else 0
    return opt
