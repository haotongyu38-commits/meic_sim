# -*- coding: utf-8 -*-
"""场地可信数据源 reader（P06）。读取 config/field.yaml，不隐式混合两份剖面。"""
from __future__ import annotations

from pathlib import Path
from typing import Any, Dict

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PATH = ROOT / "config" / "field.yaml"


def load_field(path=None) -> Dict[str, Any]:
    p = Path(path) if path else DEFAULT_PATH
    data = yaml.safe_load(p.read_text(encoding="utf-8"))
    if data.get("schema") != "meic_sim.field.v1":
        raise ValueError("unsupported field schema")
    if data.get("active") not in data.get("profiles", {}):
        raise ValueError("active field profile missing")
    return data


def active_profile(cfg=None):
    cfg = cfg or load_field()
    return cfg["profiles"][cfg["active"]]


def height_at(x: float, z: float, geometry: Dict[str, Any]) -> float:
    """与 Nuwa-R1/src/field.generated.js 完全相同的生成高度函数（web 坐标）。"""
    ax, az = abs(x), abs(z)
    l2, l1 = geometry["l2"], geometry["l1"]
    if ax <= l2["half_extent"] and az <= l2["half_extent"]:
        return float(l2["top"])
    if ax <= l1["half_extent"] and az <= l1["half_extent"]:
        return float(l1["top"])
    lanes = geometry["lanes"]
    if not (lanes["x_min"] <= ax <= lanes["x_max"] and az <= lanes["half_length"]):
        return 0.0
    ramp = geometry["ramp"]
    if z < ramp["z1"]:
        return float(ramp["top"]) * (z - ramp["z0"]) / (ramp["z1"] - ramp["z0"])
    stairs = geometry["stairs"]
    if z < stairs[0]["z_from"]:
        return float(l1["top"])
    for band in stairs:
        if band["z_from"] <= z <= band["z_to"]:
            return float(band["top"])
    return 0.0
