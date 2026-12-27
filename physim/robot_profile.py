# -*- coding: utf-8 -*-
"""P07 robot_profile：四舵轮参数化样车（不是实车 URDF）。

没有实车 URDF/Xacro/mesh 时只允许此参数化样车，标签 parametric_sample_unverified；
任何“实车 URDF 已加载”的声明都必须有真实文件与检查结果。
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Tuple

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PATH = ROOT / "config" / "robot.profile.yaml"


@dataclass
class RobotProfile:
    robot_id: str
    status: str
    drive: str
    modules: List[Tuple[float, float]]
    wheel_radius: float
    base_mass: float
    wheel_mass: float
    steer_mass: float
    base_half_size: Tuple[float, float, float]
    base_pos_z: float
    base_z: float
    urdf: str | None = None
    notes: str = ""
    raw: dict = field(default_factory=dict)


def load_robot_profile(path=None, name=None) -> RobotProfile:
    cfg = yaml.safe_load(Path(path or DEFAULT_PATH).read_text(encoding="utf-8"))
    if cfg.get("schema") != "meic_sim.robot_profile.v1":
        raise ValueError("unsupported robot profile schema")
    key = name or cfg.get("active")
    if key not in cfg.get("profiles", {}):
        raise ValueError("robot profile missing: %s" % key)
    p = cfg["profiles"][key]
    if p.get("drive") != "four_swerve":
        raise ValueError("正式 BR 必须是 four_swerve: %s" % p.get("drive"))
    mods = [tuple(map(float, m)) for m in p["modules"]]
    if len(mods) != 4:
        raise ValueError("four_swerve 需要 4 个模块")
    if float(p["wheel_radius"]) <= 0 or float(p["base_mass"]) <= 0:
        raise ValueError("wheel_radius/base_mass 必须为正")
    return RobotProfile(
        robot_id=p["robot_id"], status=p["status"], drive=p["drive"],
        modules=mods, wheel_radius=float(p["wheel_radius"]),
        base_mass=float(p["base_mass"]), wheel_mass=float(p["wheel_mass"]),
        steer_mass=float(p["steer_mass"]),
        base_half_size=tuple(map(float, p["base_half_size"])),
        base_pos_z=float(p["base_pos_z"]), base_z=float(p["base_z"]),
        urdf=p.get("urdf"), notes=p.get("notes", ""), raw=p,
    )
