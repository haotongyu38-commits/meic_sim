# -*- coding: utf-8 -*-
"""P06 软件几何一致性：同一 config/field.yaml 生成的高度图 vs MuJoCo 碰撞体射线。

- 只比较“地形面”，跳过栏杆/隔断/中央基座等不是可行驶面的碰撞体（名称过滤）。
- 采样左右两条通道、各级踏面、坡口/坡顶、L2 边缘、交接区、塔位、球座。
- 阈值仅用于生成物一致性（平面内 ≤5 mm，边沿 ≤10 mm），不是实车容差。
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from .field_config import ROOT, active_profile, height_at, load_field

ACTIVE_XML = ROOT / "nuwa_robotics/mujoco/nuwa_go2_field.xml"
LEGACY_XML = ROOT / "nuwa_robotics/mujoco/nuwa_go2_field.xml_field_baked.xml"
OBSTACLE_WORDS = ("fence", "divider", "pedestal", "wall", "rail")


def collision_mjc(xml_path=None):
    """Extract only the static collision geoms of nuwa_rule_field and load them in MuJoCo."""
    import mujoco as mj
    path = Path(xml_path) if xml_path else ACTIVE_XML
    tree = ET.parse(path)
    room = tree.find(".//body[@name='nuwa_rule_field']")
    if room is None:
        raise ValueError("找不到 nuwa_rule_field")
    for body in list(room.iter("body")):
        for geom in list(body.findall("geom")):
            if geom.get("contype") == "0" or "mesh" in geom.attrib:
                body.remove(geom)
    xml = ('<mujoco><compiler angle="radian"/><worldbody>'
           + ET.tostring(room, encoding="unicode") + "</worldbody></mujoco>")
    model = mj.MjModel.from_xml_string(xml)
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    return model, data


def ray_height(model, data, x, z, height=3.0):
    """World height at (web x, web z) -> MuJoCo (x, -z). Returns (h, geom_name)."""
    import mujoco as mj
    gid = np.array([-1], np.int32)
    p = np.array([float(x), -float(z), float(height)])
    r = mj.mj_ray(model, data, p, np.array([0.0, 0.0, -1.0]), None, True, -1, gid)
    if r < 0:
        return None, ""
    name = model.geom(int(gid[0])).name if gid[0] >= 0 else ""
    return float(height - r), name


def is_obstacle(name: str) -> bool:
    return any(w in (name or "") for w in OBSTACLE_WORDS)


def _grid_points(profile):
    g = profile["geometry"]
    pts = []
    lane_x = np.arange(g["lanes"]["x_min"] + 0.02, g["lanes"]["x_max"] - 0.015, 0.08)
    for sgn in (-1, 1):
        for ax in lane_x:
            for z in np.arange(-2.68, 2.681, 0.04):
                pts.append((sgn * float(ax), float(z), "lane"))
    for x in np.arange(-2.9, 2.901, 0.1):
        for z in np.arange(-2.9, 2.901, 0.05):
            pts.append((float(x), float(z), "platform"))
    # 塔位、球座、交接区
    for z in (2.7, -2.7):
        for x in (-2.7, 0.0, 2.7):
            pts.append((x, z, "tower_l1"))
    for z in (1.25, -1.25):
        for x in (-1.25, 1.25):
            pts.append((x, z, "tower_l2"))
    pts += [(0.0, -4.25, "ball"), (0.0, 4.25, "cap_area"),
            (-3.662, 1.3, "transfer"), (3.662, 1.3, "transfer")]
    return pts


def compare_heights(profile=None, cfg=None, xml_path=None):
    cfg = cfg or load_field()
    profile = profile or cfg["profiles"][cfg["active"]]
    g = profile["geometry"]
    model, data = collision_mjc(xml_path)
    rows, mismatches = [], []
    max_abs = 0.0
    for x, z, kind in _grid_points(profile):
        expected = height_at(x, z, g)
        got, geom = ray_height(model, data, x, z)
        if is_obstacle(geom):
            continue
        delta = None if got is None else (got - expected) * 1000.0
        if delta is not None:
            max_abs = max(max_abs, abs(delta))
        row = {"x": round(x, 4), "z": round(z, 4), "kind": kind,
               "expected_m": round(expected, 5), "xml_m": None if got is None else round(got, 5),
               "delta_mm": None if delta is None else round(delta, 3), "geom": geom}
        rows.append(row)
        if delta is None or abs(delta) > 5.0:
            mismatches.append(row)
    return {
        "schema": "meic_sim.field_consistency.v1",
        "field_id": profile.get("field_id"),
        "status": profile.get("status"),
        "source": profile.get("source"),
        "config": str(ROOT / "config/field.yaml"),
        "xml": str(xml_path or ACTIVE_XML),
        "tolerance_mm": {"interior": 5.0, "edge": 10.0},
        "samples": len(rows), "mismatch_count": len(mismatches),
        "max_abs_delta_mm": round(max_abs, 3),
        "mismatches": mismatches[:200], "rows": rows,
    }


def edge_table(profile=None, cfg=None):
    """边沿前后 10 mm 的高度跳变表（验证边沿位置与高度）。"""
    cfg = cfg or load_field()
    profile = profile or cfg["profiles"][cfg["active"]]
    g = profile["geometry"]
    model, data = collision_mjc()
    edges = []
    ramp = g["ramp"]
    for x in (3.5, -3.5):
        for z in (ramp["z1"], *[b["z_from"] for b in g["stairs"]], g["stairs"][-1]["z_to"]):
            a, ga = ray_height(model, data, x, z - 0.012)
            b, gb = ray_height(model, data, x, z + 0.012)
            edges.append({"x": x, "z": z, "before_m": None if a is None else round(a, 4),
                          "after_m": None if b is None else round(b, 4), "geom_before": ga, "geom_after": gb})
    for ax in (g["l2"]["half_extent"], g["l1"]["half_extent"]):
        for x in (-ax, ax):
            a, ga = ray_height(model, data, x - 0.012, 0.0)
            b, gb = ray_height(model, data, x + 0.012, 0.0)
            edges.append({"x": x, "z": 0.0, "before_m": None if a is None else round(a, 4),
                          "after_m": None if b is None else round(b, 4), "geom_before": ga, "geom_after": gb})
    return edges


def heatmap_png(report, path):
    from PIL import Image, ImageDraw
    width, height = 900, 900
    img = Image.new("RGB", (width, height), (255, 255, 255))
    d = ImageDraw.Draw(img)

    def px(x, z):
        return int((x + 4.2) / 8.4 * width), int((z + 4.5) / 9.0 * height)

    for row in report["rows"]:
        delta = row["delta_mm"]
        if delta is None:
            color = (0, 0, 0)
        else:
            v = min(255, int(abs(delta) / 10 * 255))
            color = (255, 0, 0) if delta > 0 else (0, 0, 255) if delta < 0 else (0, 180, 0)
            color = (v, 255 - v, 40)
        x, y = px(row["x"], row["z"])
        d.point((x, y), fill=color)
    d.text((10, 10), f"field {report['field_id']} samples={report['samples']} "
                     f"mismatch={report['mismatch_count']} max={report['max_abs_delta_mm']}mm",
           fill=(0, 0, 0))
    img.save(path)
    return path
