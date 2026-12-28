#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""从用户提供的 女娲补天-R1-V4.zip 的 Nuwa-R1/src/vehicle.js 提取四舵轮与机构参数，
生成 robots/br_nuwa_v4.urdf 与 models/nuwa_r1_v4/derived_model.json。

注意：vehicle.js README 明确说 "TR 四舵轮几何参考 app_chassis_data.c；上装/BR/动作
时长是示意，不是实测 CAD"。因此这里导出的 URDF/惯量都是示意参数（source_status=
illustrative_from_vehicle_js），不是实车认证 URDF；没有任何 Go2/Go1 模型参与。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
import zipfile
import yaml
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from physim import br_mechanisms as mech

SRC_DIR = ROOT / "models/nuwa_r1_v4"
SRC_JS = SRC_DIR / "vehicle.js"
URDF_OUT = ROOT / "robots/br_nuwa_v4.urdf"
DERIVED_OUT = SRC_DIR / "derived_model.json"
PROVENANCE_OUT = SRC_DIR / "PROVENANCE.md"
ZIP_SHA = "17500177f2789634636a4fe5cb9b904153aead983861a95d67396bf175d436ee"
JS_SHA = "9991154e2a20fdc2d4965c872b34272ddb1872ca5ff54b1f1b418de69bc5f158"


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def extract_from_js(text: str) -> dict:
    def num(pattern):
        m = re.search(pattern, text)
        if not m:
            raise ValueError("vehicle.js 中找不到 " + pattern)
        return float(m.group(1))
    return {
        "offset_m": num(r"const OFFSET = (\.?[\d.]+)"),
        "wheel_radius_m": num(r"const RADIUS = (\.?[\d.]+)"),
        "deck_height_m": num(r"const deck = (\.?[\d.]+)"),
        "br_crest_m": num(r"const crest = builder \? (\d+) : \d+") / 1000.0,
        "wheel_width_m": 0.057,   # vehicle.js: cyl(tyre, ..., 52.5, 57, axle, 24) [mm]
        "base_length_m": 0.606,   # frame(): carbon deck plate 588 x 606 x 25 [mm]
        "base_width_m": 0.588,
        "base_height_m": 0.083,   # crest? deck 204 mm; base_link reference 121 mm
        "base_link_height_m": 0.121,
        "lift_min_m": 0.245, "lift_max_m": 1.06,
        "reach_min_m": 0.065, "reach_max_m": 0.586,
        "jaw_span_min_m": 0.10, "jaw_span_max_m": 0.175,
        "jaw_span_initial_m": 0.183,
        "grip_radius_block_m": 0.175, "grip_radius_cap_m": 0.10,
        "grip_radius_ball_m": 0.105, "br_cargo_slots": 2,
        "steer_axes": 4, "wheel_axes": 4,
    }


def box_inertia(mass, sx, sy, sz):
    return (mass * (sy * sy + sz * sz) / 12.0,
            mass * (sx * sx + sz * sz) / 12.0,
            mass * (sx * sx + sy * sy) / 12.0)


def cylinder_inertia(mass, radius, height):
    return (mass * (3 * radius * radius + height * height) / 12.0,
            mass * radius * radius / 2.0,
            mass * (3 * radius * radius + height * height) / 12.0)


def inertial(mass, ixx, iyy, izz, ox=0.0, oy=0.0, oz=0.0):
    return (f'    <inertial>\n'
            f'      <origin xyz="{ox:.6f} {oy:.6f} {oz:.6f}" rpy="0 0 0"/>\n'
            f'      <mass value="{mass:.6f}"/>\n'
            f'      <inertia ixx="{ixx:.8f}" ixy="0" ixz="0" iyy="{iyy:.8f}" iyz="0" izz="{izz:.8f}"/>\n'
            f'    </inertial>\n')


def visual_box(x, y, z, sx, sy, sz):
    return (f'    <visual><origin xyz="{x:.6f} {y:.6f} {z:.6f}" rpy="0 0 0"/>'
            f'<geometry><box size="{sx:.6f} {sy:.6f} {sz:.6f}"/></geometry>'
            f'<material name="alloy"><color rgba="0.25 0.55 0.75 1"/></material></visual>\n')


def collision_box(x, y, z, sx, sy, sz):
    return (f'    <collision><origin xyz="{x:.6f} {y:.6f} {z:.6f}" rpy="0 0 0"/>'
            f'<geometry><box size="{sx:.6f} {sy:.6f} {sz:.6f}"/></geometry></collision>\n')


def visual_cylinder(r, h, xyz="0 0 0", rpy="0 0 0", color="0.10 0.12 0.15 1"):
    return (f'    <visual><origin xyz="{xyz}" rpy="{rpy}"/>'
            f'<geometry><cylinder radius="{r:.6f}" length="{h:.6f}"/></geometry>'
            f'<material name="tyre"><color rgba="{color}"/></material></visual>\n')


def collision_cylinder(r, h, xyz="0 0 0", rpy="0 0 0"):
    return (f'    <collision><origin xyz="{xyz}" rpy="{rpy}"/>'
            f'<geometry><cylinder radius="{r:.6f}" length="{h:.6f}"/></geometry></collision>\n')


def apply_colored_mesh_visuals(urdf_text: str, manifest_path: Path, urdf_dir: Path) -> str:
    """Replace primitive visuals with the real vehicle.js mesh visuals (per-color OBJ)."""
    if not manifest_path.is_file():
        return urdf_text
    manifest = json.loads(manifest_path.read_text())
    import xml.etree.ElementTree as ET
    root = ET.fromstring(urdf_text)
    colors = set()
    for link_def in manifest.get("links", {}).values():
        for group in link_def.get("groups", []):
            colors.add(group["color_hex"].lower())
    # top-level materials before links (consumers may resolve names in document order)
    mats = []
    for hexcol in sorted(colors):
        mat = ET.Element("material", {"name": "c_" + hexcol})
        rgb = [int(hexcol[i:i+2], 16) / 255.0 for i in (0, 2, 4)]
        ET.SubElement(mat, "color", {"rgba": f"{rgb[0]:.6f} {rgb[1]:.6f} {rgb[2]:.6f} 1.0"})
        mats.append(mat)
    for i, mat in enumerate(mats):
        root.insert(i, mat)
    for link_name, link_def in manifest.get("links", {}).items():
        link = root.find(f"link[@name='{link_name}']")
        if link is None:
            continue
        for vis in list(link.findall("visual")):
            link.remove(vis)
        for group in link_def.get("groups", []):
            mesh_path = Path(group["mesh"])
            # mesh filename is relative to the URDF file location
            import os
            rel = os.path.relpath(ROOT / mesh_path, urdf_dir)
            vis = ET.SubElement(link, "visual")
            ET.SubElement(vis, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
            geom = ET.SubElement(vis, "geometry")
            ET.SubElement(geom, "mesh", {"filename": rel})
            ET.SubElement(vis, "material", {"name": "c_" + group["color_hex"].lower()})
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode") + "\n"


def build_urdf(d: dict, extrinsics: dict | None = None) -> str:
    """URDF: base_link origin is the robot body frame (0.121 m above ground at rest)."""
    offset = d["offset_m"]
    radius = d["wheel_radius_m"]
    width = d["wheel_width_m"]
    base_z = d["base_link_height_m"]
    modules = [("front_left", offset, offset), ("front_right", offset, -offset),
               ("rear_left", -offset, offset), ("rear_right", -offset, -offset)]
    module_z = radius - base_z  # = -0.067
    L, W, H = d["base_length_m"], d["base_width_m"], d["base_height_m"]
    base_mass = 26.0
    wheel_mass = 1.0
    steer_mass = 0.5
    lift_mass = 2.0
    reach_mass = 1.0
    jaw_mass = 0.4
    tool_mass = 0.2

    out = []
    out.append('<?xml version="1.0"?>\n')
    out.append('<robot name="br_nuwa_v4">\n')
    out.append('  <!-- Generated by scripts/import_nuwa_v4_model.py from the user supplied\n'
               '       Nuwa-R1-V4.zip / Nuwa-R1/src/vehicle.js (sha256 9991154e2a20...).\n'
               '       Source status: illustrative_from_vehicle_js, NOT surveyed real CAD. -->\n')
    out.append('  <material name="alloy"><color rgba="0.25 0.55 0.75 1"/></material>\n')
    out.append('  <material name="tyre"><color rgba="0.10 0.12 0.15 1"/></material>\n')

    # base link
    out.append('  <link name="base_link">\n')
    bi = box_inertia(base_mass, L, W, H)
    out.append(inertial(base_mass, *bi, 0, 0, H / 2))
    out.append(visual_box(0, 0, H / 2, L, W, H))
    out.append(collision_box(0, 0, H / 2, L, W, H))
    # two bumper bars like vehicle.js
    out.append(visual_box(L / 2, 0, H * 0.55, 0.035, 0.50, 0.07))
    out.append(visual_box(-L / 2, 0, H * 0.55, 0.035, 0.50, 0.07))
    out.append('  </link>\n\n')

    for name, x, y in modules:
        out.append(f'  <link name="steer_{name}_link">\n')
        si = box_inertia(steer_mass, 0.06, 0.06, 0.10)
        out.append(inertial(steer_mass, *si, 0, 0, 0))
        out.append(visual_box(0, 0, 0, 0.06, 0.06, 0.10))
        out.append(collision_box(0, 0, 0, 0.06, 0.06, 0.10))
        out.append('  </link>\n')
        out.append(f'  <link name="wheel_{name}_link">\n')
        wi = cylinder_inertia(wheel_mass, radius, width)
        # cylinder axis is local y after rpy roll=pi/2; inertia iyy is the spin axis
        out.append(inertial(wheel_mass, wi[0], wi[2], wi[0], 0, 0, 0))
        out.append(visual_cylinder(radius, width, rpy="1.570796 0 0"))
        out.append(collision_cylinder(radius, width, rpy="1.570796 0 0"))
        out.append('  </link>\n')
        out.append(f'  <joint name="steer_{name}_joint" type="continuous">\n'
                   f'    <parent link="base_link"/><child link="steer_{name}_link"/>\n'
                   f'    <origin xyz="{x:.6f} {y:.6f} {module_z:.6f}" rpy="0 0 0"/>\n'
                   f'    <axis xyz="0 0 1"/>\n'
                   f'    <limit effort="30" velocity="6"/>\n'
                   f'  </joint>\n')
        out.append(f'  <joint name="wheel_{name}_joint" type="continuous">\n'
                   f'    <parent link="steer_{name}_link"/><child link="wheel_{name}_link"/>\n'
                   f'    <origin xyz="0 0 0" rpy="0 0 0"/>\n'
                   f'    <axis xyz="0 1 0"/>\n'
                   f'    <limit effort="15" velocity="40"/>\n'
                   f'  </joint>\n\n')

    # lift + reach + TCP
    lift_origin = d["lift_min_m"] - base_z
    lift_travel = d["lift_max_m"] - d["lift_min_m"]
    reach_origin = d["reach_min_m"]
    reach_travel = d["reach_max_m"] - d["reach_min_m"]
    out.append('  <link name="lift_link">\n')
    li = box_inertia(lift_mass, 0.10, 0.44, lift_travel)
    out.append(inertial(lift_mass, *li, 0, 0, lift_travel / 2))
    out.append(visual_box(0, 0, lift_travel / 2, 0.04, 0.40, lift_travel))
    out.append(collision_box(0, 0, lift_travel / 2, 0.04, 0.40, lift_travel))
    out.append('  </link>\n')
    out.append('  <joint name="lift_joint" type="prismatic">\n'
               f'    <parent link="base_link"/><child link="lift_link"/>\n'
               f'    <origin xyz="0 0 {lift_origin:.6f}" rpy="0 0 0"/>\n'
               f'    <axis xyz="0 0 1"/>\n'
               f'    <limit lower="0" upper="{lift_travel:.6f}" effort="120" velocity="0.35"/>\n'
               f'  </joint>\n\n')
    out.append('  <link name="reach_link">\n')
    ri = box_inertia(reach_mass, 0.30, 0.20, 0.10)
    out.append(inertial(reach_mass, *ri, 0, 0, 0))
    out.append(visual_box(0, 0, 0, 0.30, 0.20, 0.10))
    out.append(collision_box(0, 0, 0, 0.30, 0.20, 0.10))
    out.append('  </link>\n')
    out.append('  <joint name="reach_joint" type="prismatic">\n'
               '    <parent link="lift_link"/><child link="reach_link"/>\n'
               f'    <origin xyz="{reach_origin:.6f} 0 0" rpy="0 0 0"/>\n'
               '    <axis xyz="1 0 0"/>\n'
               f'    <limit lower="0" upper="{reach_travel:.6f}" effort="80" velocity="0.5"/>\n'
               '  </joint>\n\n')

    out.append('  <link name="wrist_link">\n'
               + inertial(mech.WRIST_MASS_KG, .0006, .0006, .0006)
               + visual_cylinder(.028, .042, rpy="0 1.570796327 0")
               + '  </link>\n')
    out.append('  <joint name="wrist_joint" type="revolute">\n'
               '    <parent link="reach_link"/><child link="wrist_link"/>\n'
               '    <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="1 0 0"/>\n'
               f'    <limit lower="{-mech.WRIST_LIMIT_RAD}" upper="{mech.WRIST_LIMIT_RAD}" effort="{mech.WRIST_EFFORT_NM}" velocity="1.0"/>\n'
               '  </joint>\n\n')

    for side, sy in (("left", 1.0), ("right", -1.0)):
        out.append(f'  <link name="jaw_{side}_link">\n')
        ji = box_inertia(jaw_mass, 0.156, 0.020, 0.099)
        out.append(inertial(jaw_mass, *ji, 0, 0, 0))
        out.append(visual_box(0, 0, 0, 0.156, 0.020, 0.099))
        out.append(collision_box(0, 0, 0, 0.156, 0.020, 0.099))
        out.append('  </link>\n')
        out.append(f'  <joint name="jaw_{side}_joint" type="prismatic">\n'
                   f'    <parent link="wrist_link"/><child link="jaw_{side}_link"/>\n'
                   f'    <origin xyz="0 {sy * d["jaw_span_min_m"]:.6f} 0" rpy="0 0 0"/>\n'
                   f'    <axis xyz="0 {sy:.0f} 0"/>\n'
                   f'    <limit lower="0" upper="{d["jaw_span_max_m"] - d["jaw_span_min_m"]:.6f}" effort="60" velocity="0.15"/>\n'
                   f'  </joint>\n\n')

    for side, sign in (("left", 1), ("right", -1)):
        name = f"climb_{side}"
        out.append(f'  <link name="{name}_link">\n'
                   + inertial(mech.SCREW_CARRIAGE_MASS_KG, .001, .001, .001)
                   + visual_box(0, 0, .035, .046, .046, .13)
                   + '  </link>\n')
        out.append(f'  <joint name="{name}_joint" type="prismatic">\n'
                   f'    <parent link="base_link"/><child link="{name}_link"/>\n'
                   f'    <origin xyz="{mech.SCREW_X_M} {sign*mech.SCREW_HALF_TRACK_M} {mech.SCREW_RETRACTED_Z_M}" rpy="0 0 0"/>\n'
                   '    <axis xyz="0 0 -1"/>\n'
                   f'    <limit lower="0" upper="{mech.SCREW_TRAVEL_M}" effort="{mech.SCREW_EFFORT_N}" velocity="0.25"/>\n'
                   '  </joint>\n')
        radius, width = mech.AUX_WHEEL_RADIUS_M, mech.AUX_WHEEL_WIDTH_M
        ia, ib, _ = cylinder_inertia(mech.AUX_WHEEL_MASS_KG, radius, width)
        out.append(f'  <link name="{name}_wheel_link">\n'
                   + inertial(mech.AUX_WHEEL_MASS_KG, ia, ib, ia)
                   + visual_cylinder(radius, width, rpy="1.570796327 0 0")
                   + collision_cylinder(radius, width, rpy="1.570796327 0 0")
                   + '  </link>\n')
        out.append(f'  <joint name="{name}_wheel_joint" type="continuous">\n'
                   f'    <parent link="{name}_link"/><child link="{name}_wheel_link"/>\n'
                   '    <origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 1 0"/>\n'
                   f'    <limit effort="{mech.AUX_WHEEL_EFFORT_NM}" velocity="3.0"/>\n'
                   '  </joint>\n\n')

    # 临时传感器安装 frame（用户 2026-12-27 授权自定义；来自 config/sensor_extrinsics.yaml）
    if extrinsics:
        for name in ("imu_link", "d455_optical_link", "mid360_link"):
            f = extrinsics["frames"][name]
            out.append(f'  <link name="{name}">\n')
            si = box_inertia(0.05, 0.03, 0.03, 0.03)
            out.append(inertial(0.05, *si, 0, 0, 0))
            out.append('  </link>\n')
            out.append(f'  <joint name="{name}_mount_joint" type="fixed">\n'
                       f'    <parent link="base_link"/><child link="{name}"/>\n'
                       f'    <origin xyz="{f["xyz_m"][0]:.6f} {f["xyz_m"][1]:.6f} {f["xyz_m"][2]:.6f}" '
                       f'rpy="{f["rpy_rad"][0]:.9f} {f["rpy_rad"][1]:.9f} {f["rpy_rad"][2]:.9f}"/>\n'
                       f'  </joint>\n\n')

    out.append('  <link name="tcp_link">\n')
    ti = (0.0001, 0.0001, 0.0001)
    out.append(f'    <inertial><origin xyz="0 0 0"/><mass value="{tool_mass}"/>'
               f'<inertia ixx="{ti[0]}" ixy="0" ixz="0" iyy="{ti[1]}" iyz="0" izz="{ti[2]}"/></inertial>\n')
    out.append('  </link>\n')
    out.append('  <joint name="tcp_joint" type="fixed">\n'
               '    <parent link="wrist_link"/><child link="tcp_link"/>\n'
               '    <origin xyz="0 0 0" rpy="0 0 0"/>\n'
               '  </joint>\n\n')

    out.append('</robot>\n')
    return ''.join(out)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--zip", default=None, help="女娲补天-R1-V4.zip")
    ap.add_argument("--vehicle-js", default=None)
    args = ap.parse_args(argv)
    if args.zip:
        z = zipfile.ZipFile(args.zip)
        names = [n for n in z.namelist() if n.endswith("Nuwa-R1/src/vehicle.js")]
        if len(names) != 1:
            raise SystemExit("zip 里应恰好有一个 Nuwa-R1/src/vehicle.js")
        SRC_DIR.mkdir(parents=True, exist_ok=True)
        SRC_JS.write_bytes(z.read(names[0]))
        zip_sha = sha(Path(args.zip))
        if zip_sha != ZIP_SHA:
            print("WARN: zip sha256 differs from recorded:", zip_sha)
    elif args.vehicle_js:
        SRC_DIR.mkdir(parents=True, exist_ok=True)
        SRC_JS.write_bytes(Path(args.vehicle_js).read_bytes())
    if not SRC_JS.is_file():
        raise SystemExit("缺少 models/nuwa_r1_v4/vehicle.js（先传 --zip 或 --vehicle-js）")
    js_sha = sha(SRC_JS)
    d = extract_from_js(SRC_JS.read_text(encoding="utf-8"))
    d["provenance"] = {
        "zip_sha256_expected": ZIP_SHA, "vehicle_js_sha256": js_sha,
        "vehicle_js_sha256_expected": JS_SHA,
        "source_status": "illustrative_from_vehicle_js",
        "note": "README: 原型 TR 四舵轮 420 mm 间距/54 mm 轮半径参考 app_chassis_data.c；上装、BR 与动作时长为示意；不是实测 CAD。"
    }
    d["assumptions"] = {
        "masses_kg": {"base": 26.0, "wheel_each": 1.0, "steer_each": 0.5,
                      "lift": 2.0, "reach": 1.0, "jaw_each": 0.4, "tcp": 0.2,
                      "total": 36.0},
        "note": "zip 不含质量/惯量；质量分配为仿真示意值，惯量由盒/圆柱公式估算，不得当实车参数。"
    }
    d["retrofit"] = {
        "source_status": "provisional_user_requested_additions",
        "wrist": {"axis": [1, 0, 0], "limit_rad": mech.WRIST_LIMIT_RAD, "mass_kg": mech.WRIST_MASS_KG},
        "center_wheels": {
            "x_m": mech.SCREW_X_M, "y_m": [mech.SCREW_HALF_TRACK_M, -mech.SCREW_HALF_TRACK_M],
            "retracted_z_m": mech.SCREW_RETRACTED_Z_M, "stroke_m": mech.SCREW_TRAVEL_M,
            "radius_m": mech.AUX_WHEEL_RADIUS_M, "width_m": mech.AUX_WHEEL_WIDTH_M,
            "slide_effort_n": mech.SCREW_EFFORT_N, "wheel_effort_nm": mech.AUX_WHEEL_EFFORT_NM,
            "carriage_mass_kg": mech.SCREW_CARRIAGE_MASS_KG, "wheel_mass_kg": mech.AUX_WHEEL_MASS_KG,
        },
    }
    # 传感器外参是用户授权的 provisional 值；URDF 与 MJCF 共用此 YAML。
    ext_path = ROOT / "config/sensor_extrinsics.yaml"
    ext = yaml.safe_load(ext_path.read_text(encoding="utf-8")) if ext_path.is_file() else None
    URDF_OUT.parent.mkdir(parents=True, exist_ok=True)
    urdf_text = build_urdf(d, ext)
    # real visual meshes from vehicle.js (per-color OBJ); collisions stay simple
    urdf_text = apply_colored_mesh_visuals(urdf_text,
        ROOT / "models/nuwa_r1_v4/mesh_manifest.json", URDF_OUT.parent)
    URDF_OUT.write_text(urdf_text, encoding="utf-8")
    DERIVED_OUT.write_text(json.dumps(d, ensure_ascii=False, indent=2) + "\n")
    PROVENANCE_OUT.write_text(
        "# Nuwa-R1-V4 模型来源\n\n"
        f"- 用户提供：`女娲补天-R1-V4.zip`，sha256 `{ZIP_SHA}`\n"
        f"- 使用文件：`Nuwa-R1/src/vehicle.js`，sha256 `{js_sha}`\n"
        "- 本目录 `vehicle.js` 为该文件的副本（只用于派生结构参数）。\n"
        "- 派生出的 URDF：`robots/br_nuwa_v4.urdf`\n"
        "- 来源状态：`illustrative_from_vehicle_js`（不是实车认证 URDF；zip README 说明上装/BR 动作是示意，"
        "TR 的 420mm/54mm 来自 app_chassis_data.c）。\n\n"
        "## 提取的模型参数\n\n"
        f"```json\n{json.dumps(d, ensure_ascii=False, indent=2)}\n```\n\n"
        "## 未从 zip 得到的内容\n\n"
        "- 无实车 URDF/Xacro/mesh；本 URDF 用 box/cylinder 几何按 vehicle.js 的毫米尺寸重建。\n"
        "- zip 未给质量、惯量、摩擦、制动、夹持力、升降行程/力矩；URDF 中质量与惯量为估算，"
        "并在 `derived_model.json.assumptions` 标记。\n"
        "- 没有 D455/MID360 安装外参；URDF 暂不伪造传感器位姿。\n"
        "- 没有 app_chassis_data.c（README 引用了它，但不在 zip 里）。\n"
    )
    print(json.dumps({"urdf": str(URDF_OUT), "vehicle_js_sha256": js_sha,
                      "derived": str(DERIVED_OUT)}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
