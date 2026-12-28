# -*- coding: utf-8 -*-
"""原版动态道具：初始 40 积木 + 12 帽子 + 1 五色石（web snapshot 位置）。

视觉：`vehicle.js createItem` 导出的原版 mesh（models/web_items）。
物理：自由刚体 + 盒/球碰撞（积木 .35 m 立方；帽 .2 m 立方；石 r=.1046 m），
      x=x_web, y=-z_web, z=y_web。towers 在 web 初始局面为空；本函数提供该初始布局。
"""
from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ITEMS = ROOT / "models/web_items/items_manifest.json"
SNAPSHOT = ROOT / "config/web_initial_snapshot.json"


def prop_layout(snapshot_path: Path = SNAPSHOT):
    snap = json.loads(Path(snapshot_path).read_text())
    out = []
    for side in ("red", "blue"):
        for i, b in enumerate(snap[side]["boxes"]):
            out.append({"name": f"prop_{side}_block_{i:02d}", "variant": f"block_{side}",
                        "kind": "block", "x": float(b["x"]), "y": -float(b["z"]),
                        "z": float(b["y"]) + 0.175, "yaw": 0.0})
    for i, c in enumerate(snap["caps"]):
        out.append({"name": f"prop_cap_{i:02d}", "variant": f"cap_o{int(c['orientation'])}",
                    "kind": "cap", "x": float(c["x"]), "y": -float(c["z"]), "z": 0.1, "yaw": 0.0})
    if snap.get("ball", {}).get("ready"):
        out.append({"name": "prop_ball", "variant": "ball", "kind": "ball",
                    "x": 0.0, "y": 4.25, "z": 0.561, "yaw": 0.0})
    return out


def props_assets_and_bodies(snapshot_path: Path = SNAPSHOT):
    man = json.loads(ITEMS.read_text())
    layout = prop_layout(snapshot_path)
    mesh_assets, mat_assets, bodies = [], [], []
    mesh_map, mat_map = {}, {}
    for p in layout:
        variant = p["variant"]
        v = man["items"][variant]
        geoms, col = [], None
        for gi, g in enumerate(v["groups"]):
            key = (variant, gi)
            if key not in mesh_map:
                mname = f"imesh_{variant}_{gi}"
                mesh_map[key] = mname
                mesh_assets.append(f'<mesh name="{mname}" file="{(ROOT / "models/web_items" / g["mesh"]).as_posix()}" inertia="shell"/>')
            hx = g["hex"].lower()
            if hx not in mat_map:
                matname = f"imat_{hx}"
                mat_map[hx] = matname
                rgb = [int(hx[j:j + 2], 16) / 255.0 for j in (0, 2, 4)]
                mat_assets.append(f'<material name="{matname}" rgba="{rgb[0]:.5f} {rgb[1]:.5f} {rgb[2]:.5f} 1"/>')
            geoms.append(f'<geom type="mesh" mesh="{mesh_map[key]}" material="{mat_map[hx]}" '
                         f'contype="0" conaffinity="0" group="2" mass="0"/>')
        if p["kind"] == "block":
            coll = '<geom type="box" size="0.1745 0.1745 0.1745" mass="0.25" group="1" contype="2" conaffinity="3" friction="0.7 0.005 0.0001"/>'
        elif p["kind"] == "cap":
            coll = '<geom type="box" size="0.099 0.099 0.099" mass="0.10" group="1" contype="2" conaffinity="3" friction="0.7 0.005 0.0001"/>'
        else:
            coll = '<geom type="sphere" size="0.1046" mass="0.20" group="1" contype="2" conaffinity="3" friction="0.7 0.005 0.0001" rgba="1 0.75 0.15 1"/>'
        bodies.append(f'<body name="{p["name"]}" pos="{p["x"]:.5f} {p["y"]:.5f} {p["z"]:.5f}">'
                      f'<freejoint/>' + coll + "".join(geoms) + '</body>')
    return "".join(mesh_assets), "".join(mat_assets), "".join(bodies), len(layout)
