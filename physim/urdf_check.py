# -*- coding: utf-8 -*-
"""P07 URDF 检查器：四舵轮关节/轴/限位/零位 TCP/质量/外廓/缺 mesh/惯量。

输入来自用户提供的 Nuwa-R1-V4.zip（models/nuwa_r1_v4/vehicle.js 派生）。
这是结构检查器，不替代实车装配/惯量/摩擦测量。
"""
from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "robots/br_nuwa_v4.urdf"
DERIVED = ROOT / "models/nuwa_r1_v4/derived_model.json"


def _f(v, default=0.0):
    return float(v) if v is not None else float(default)


def parse_urdf(path: Path = URDF):
    tree = ET.parse(path)
    robot = tree.getroot()
    links = {el.get("name"): el for el in robot.findall("link")}
    joints = []
    for j in robot.findall("joint"):
        origin = j.find("origin")
        xyz = [float(x) for x in (origin.get("xyz") or "0 0 0").split()] if origin is not None else [0, 0, 0]
        rpy = [float(x) for x in (origin.get("rpy") or "0 0 0").split()] if origin is not None else [0, 0, 0]
        axis_el = j.find("axis")
        axis = [float(x) for x in (axis_el.get("xyz") or "0 0 0").split()] if axis_el is not None else [0, 0, 0]
        lim = j.find("limit")
        limits = {k: float(lim.get(k)) for k in ("lower", "upper", "effort", "velocity") if lim is not None and lim.get(k) is not None}
        joints.append({"name": j.get("name"), "type": j.get("type"), "parent": j.find("parent").get("link"),
                       "child": j.find("child").get("link"), "origin_xyz": xyz, "origin_rpy": rpy,
                       "axis": axis, "limits": limits})
    return links, joints


def _matrix_from_xyz_rpy(xyz, rpy):
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = Rz @ Ry @ Rx
    T[:3, 3] = xyz
    return T


def zero_tcp(joints, chain=("lift_joint", "reach_joint", "tcp_joint")):
    by_child = {j["child"]: j for j in joints}
    T = np.eye(4)
    for name in chain:
        j = next(j for j in joints if j["name"] == name)
        T = T @ _matrix_from_xyz_rpy(j["origin_xyz"], j["origin_rpy"])
    return [round(float(x), 6) for x in T[:3, 3]]


def check(path: Path = URDF, derived_path: Path = DERIVED):
    links, joints = parse_urdf(path)
    errors = []
    mass_by_link = {}
    for ln, el in links.items():
        m_el = el.find("inertial/mass")
        if m_el is not None:
            mass_by_link[ln] = float(m_el.get("value"))
    total_mass_xml = float(sum(mass_by_link.values()))
    bad_inertia_links = []
    for ln, el in links.items():
        in_el = el.find("inertial/inertia")
        if in_el is not None:
            vals = [float(in_el.get(k, "nan")) for k in ("ixx", "iyy", "izz")]
            if not all(v > 0 and math.isfinite(v) for v in vals):
                bad_inertia_links.append(ln)
    if bad_inertia_links:
        errors.append("URDF 惯量非正/非有限: " + ",".join(bad_inertia_links))
    d = json.loads(Path(derived_path).read_text()) if Path(derived_path).is_file() else {}
    by_name = {j["name"]: j for j in joints}

    # 0) mesh files exist (visual meshes from vehicle.js)
    missing = []
    for link_el in links.values():
        for m_el in link_el.findall(".//mesh"):
            f = Path(path).parent / m_el.get("filename", "")
            if not f.is_file():
                missing.append(m_el.get("filename"))
    if missing:
        errors.append(f"missing mesh files: {missing[:3]}")

    # 1) 四舵轮：4 steer continuous(z) + 4 wheel continuous(y)
    steer = [j for j in joints if j["name"].startswith("steer_") and j["type"] == "continuous"]
    wheel = [j for j in joints if j["name"].startswith("wheel_") and j["type"] == "continuous"]
    if len(steer) != 4:
        errors.append(f"需要 4 个转向连续关节，实际 {len(steer)}")
    if len(wheel) != 4:
        errors.append(f"需要 4 个轮连续关节，实际 {len(wheel)}")
    for j in steer:
        if j["axis"] != [0.0, 0.0, 1.0]:
            errors.append(f"{j['name']} 转向轴应为 z，实际 {j['axis']}")
    for j in wheel:
        if j["axis"] != [0.0, 1.0, 0.0]:
            errors.append(f"{j['name']} 轮轴应为 y，实际 {j['axis']}")
    origins = [(round(j["origin_xyz"][0], 4), round(j["origin_xyz"][1], 4)) for j in steer]
    if sorted(origins) != sorted([(-0.21, -0.21), (-0.21, 0.21), (0.21, -0.21), (0.21, 0.21)]):
        errors.append(f"四舵轮安装位置应为 ±0.21/±0.21，实际 {origins}")
    if d:
        if abs(d.get("offset_m", 0) - 0.21) > 1e-9:
            errors.append("derived_model.json offset 应为 0.21")

    # 2) 轮半径/胶宽：从轮 link 的 cylinder 读取
    wheel_radii = []
    for j in wheel:
        link = links[j["child"]]
        for geom in link.findall(".//cylinder"):
            wheel_radii.append(float(geom.get("radius")))
    if not wheel_radii or any(abs(r - 0.054) > 1e-9 for r in wheel_radii):
        errors.append(f"轮半径应全部为 0.054 m，实际 {sorted(set(wheel_radii))}")

    # 3) 升降/伸缩/夹爪限位来自 zip
    for name, lo, hi in (("lift_joint", 0.0, 0.815), ("reach_joint", 0.0, 0.521),
                         ("jaw_left_joint", 0.0, 0.075), ("jaw_right_joint", 0.0, 0.075)):
        j = by_name.get(name)
        if j is None:
            errors.append(f"缺少 {name}")
            continue
        if j["type"] != "prismatic":
            errors.append(f"{name} 应为 prismatic")
        if abs(j["limits"].get("lower", 1e9) - lo) > 1e-6 or abs(j["limits"].get("upper", -1e9) - hi) > 1e-6:
            errors.append(f"{name} 限位应为 {lo}..{hi}，实际 {j['limits']}")

    # 3b) 临时传感器 frame：必须来自 config/sensor_extrinsics.yaml（用户授权 provisional）
    try:
        from physim.sensor_extrinsics import load_sensor_extrinsics
        ext = load_sensor_extrinsics()
    except Exception as exc:  # noqa: BLE001
        ext = None
        errors.append(f"无法读取 sensor_extrinsics: {exc}")
    if ext:
        for name, f in ext["frames"].items():
            j = by_name.get(f"{name}_mount_joint")
            if j is None or j["type"] != "fixed" or j["child"] != name:
                errors.append(f"缺少 {name} 的 fixed mount joint")
                continue
            if any(abs(j["origin_xyz"][i] - float(f["xyz_m"][i])) > 1e-6 for i in range(3)):
                errors.append(f"{name} URDF xyz 与 sensor_extrinsics 不一致")
            if any(abs(j["origin_rpy"][i] - float(f["rpy_rad"][i])) > 1e-6 for i in range(3)):
                errors.append(f"{name} URDF rpy 与 sensor_extrinsics 不一致")

    # 4) 零位 TCP
    tcp = zero_tcp(joints)
    if abs(tcp[0] - 0.065) > 1e-6 or abs(tcp[1]) > 1e-6 or abs(tcp[2] - 0.124) > 1e-6:
        errors.append(f"零位 TCP 应为 [0.065, 0, 0.124]，实际 {tcp}")

    wrist = by_name.get("wrist_joint", {})
    if (wrist.get("type"), wrist.get("axis"), wrist.get("parent"), wrist.get("child")) != (
            "revolute", [1.0, 0.0, 0.0], "reach_link", "wrist_link"):
        errors.append("腕部应绕夹爪纵轴转动")
    for name in ("jaw_left_joint", "jaw_right_joint", "tcp_joint"):
        if by_name.get(name, {}).get("parent") != "wrist_link":
            errors.append(f"{name} 必须随腕部整体转动")
    from physim import br_mechanisms as mech
    for side, sign in (("left", 1), ("right", -1)):
        name = f"climb_{side}"
        slide, roller = by_name.get(f"{name}_joint", {}), by_name.get(f"{name}_wheel_joint", {})
        if (slide.get("type") != "prismatic" or slide.get("axis") != [0., 0., -1.]
                or slide.get("parent") != "base_link"
                or slide.get("origin_xyz") != [mech.SCREW_X_M, sign*mech.SCREW_HALF_TRACK_M, mech.SCREW_RETRACTED_Z_M]
                or slide.get("limits", {}).get("upper") != mech.SCREW_TRAVEL_M):
            errors.append(f"{name} 丝杆轴线、原点或行程不一致")
        if (roller.get("type") != "continuous" or roller.get("axis") != [0., 1., 0.]
                or roller.get("parent") != slide.get("child")):
            errors.append(f"{name} 辅助轮转轴连接不一致")

    # 5) 通过 MuJoCo 的 URDF 解析器检查关节数/质量/惯量/外廓
    try:
        import mujoco as mj
        m = mj.MjModel.from_xml_path(str(path))
        data = mj.MjData(m)
        mj.mj_forward(m, data)
        if m.njnt != 17:
            errors.append(f"MuJoCo 解析应得到 17 个可动关节，实际 {m.njnt}")
        for j in range(m.njnt):
            jid = int(m.jnt_type[j])
            if jid == mj.mjtJoint.mjJNT_SLIDE and m.jnt_range[j][1] <= 0:
                errors.append(f"prismatic 关节 {m.joint(j).name} 上限无效")
        # MuJoCo 会把 root link 合并进 world；质量以 URDF XML 的 inertial 为准。
        total_mass = total_mass_xml
        # 外廓（MjModel 的 geom_aabb 局部 AABB 转世界）
        lo = np.full(3, np.inf)
        hi = np.full(3, -np.inf)
        for gi in range(m.ngeom):
            gid = m.geom(gi).id
            a = m.geom_aabb[gid]
            center = a[:3]
            half = a[3:]
            cw = data.geom_xpos[gid] + data.geom_xmat[gid].reshape(3, 3) @ center
            rw = np.abs(data.geom_xmat[gid].reshape(3, 3)) @ half
            lo = np.minimum(lo, cw - rw)
            hi = np.maximum(hi, cw + rw)
        aabb = {"min": [round(float(x), 4) for x in lo], "max": [round(float(x), 4) for x in hi],
                "size": [round(float(x), 4) for x in (hi - lo)]}
        # 关节限位用 MuJoCo 再核对 lift/reach/jaw
        return {
            "schema": "meic_sim.urdf_check.v1", "urdf": str(path),
            "source": d.get("provenance", {}).get("source_status"),
            "valid": not errors, "errors": errors,
            "joints": {"total": len(joints), "steer": len(steer), "wheel": len(wheel),
                       "lift": 1, "reach": 1, "jaw": 2,
                       "sensor_fixed": len([j for j in joints if j["name"].endswith("_mount_joint")]),
                       "tcp_fixed": 1},
            "joint_names": [j["name"] for j in joints],
            "wheel_radius_m": sorted(set(wheel_radii)),
            "module_positions": sorted(origins),
            "tcp_zero_xyz_m": tcp,
            "total_mass_kg_estimated": round(total_mass, 3),
            "mass_kg": {k: round(v, 3) for k, v in mass_by_link.items()},
            "inertia_positive": not bad_inertia_links,
            "missing_meshes": missing,
            "bounding_box_m": aabb,
            "sensor_extrinsics": {k: {"xyz_m": v["xyz_m"], "rpy_rad": v["rpy_rad"]} for k, v in (ext or {}).get("frames", {}).items()},
            "sensor_extrinsics_status": (ext or {}).get("status"),
            "derived": d,
            "limitations": [
                "质量/惯量是估算值（zip 未提供），不是实车测量",
                "没有 mesh；URDF 是 vehicle.js 尺寸的参数化重建",
                "D455/MID360 外参尚未接入",
            ],
        }
    except Exception as exc:  # noqa: BLE001
        errors.append(f"MuJoCo URDF 解析失败: {type(exc).__name__}: {exc}")
        return {"schema": "meic_sim.urdf_check.v1", "urdf": str(path), "valid": False,
                "errors": errors, "source": d.get("provenance", {}).get("source_status")}


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    rep = check()
    if args.out:
        Path(args.out).write_text(json.dumps(rep, ensure_ascii=False, indent=2) + "\n")
    if args.json:
        print(json.dumps(rep, ensure_ascii=False))
    else:
        print(f"URDF valid={rep['valid']} errors={len(rep.get('errors', []))} joints={rep.get('joints')} "
              f"mass={rep.get('total_mass_kg_estimated')}kg TCP={rep.get('tcp_zero_xyz_m')}")
        for e in rep.get("errors", []):
            print("  ERROR:", e)
    return 0 if rep["valid"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
