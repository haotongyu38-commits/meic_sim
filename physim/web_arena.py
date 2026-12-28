# -*- coding: utf-8 -*-
"""网页版场馆资产（Nuwa-R1/src/arena.js buildArena）导入 MuJoCo 的 helper。

`Nuwa-R1/scripts/export_arena.mjs` 把 buildArena(scene) 的 115 mesh/28k tris 烘焙为
101 个按外观分组的 OBJ + 7 张原版 canvas 贴图（2048² 等），坐标变换 web(x,y,z)
→ MuJoCo(x,-z,y)。这里读取 `models/web_arena/arena_manifest.json` 生成 MJCF：
- 视觉：原版材质/贴图，geom group=2 contype=0（不参与碰撞）；
- 碰撞：沿用 `nuwa_go2_field.xml` 的 web_v4 碰撞 geom（去掉其色块 visual）。
"""
from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ARENA_DIR = ROOT / "models/web_arena"
MANIFEST = ARENA_DIR / "arena_manifest.json"
FIELD_XML = ROOT / "nuwa_robotics/mujoco/nuwa_go2_field.xml"


def arena_assets_and_geoms(manifest_path: Path = MANIFEST):
    man = json.loads(Path(manifest_path).read_text())
    assets, geoms = [], []
    texname = {}
    for i, g in enumerate(man["groups"]):
        matname = f"wamat_{i:03d}"
        if g.get("map"):
            tk = g["map"]
            if tk not in texname:
                t = man["textures"][tk]
                tname = f"watex_{len(texname):02d}"
                texname[tk] = tname
                assets.append(f'<texture name="{tname}" type="2d" file="{(ARENA_DIR / t["file"]).as_posix()}"/>')
            m = f'<material name="{matname}" texture="{texname[tk]}" specular="0.15" shininess="0.3" rgba="1 1 1 1"/>'
        else:
            h = g.get("hex", "ffffff")
            rgb = [int(h[j:j + 2], 16) / 255.0 for j in (0, 2, 4)]
            m = f'<material name="{matname}" rgba="{rgb[0]:.5f} {rgb[1]:.5f} {rgb[2]:.5f} 1" specular="0.25" shininess="0.35"/>'
        assets.append(m)
        mname = f"wamesh_{i:03d}"
        assets.append(f'<mesh name="{mname}" file="{(ARENA_DIR / g["file"]).as_posix()}" inertia="shell"/>')
        geoms.append(f'<geom name="arena_vis_{i:03d}" type="mesh" mesh="{mname}" material="{matname}" '
                     f'contype="0" conaffinity="0" group="2" mass="0"/>')
    return "".join(assets), "".join(geoms), man["stats"]


def collision_only_field_xml() -> str:
    """Reuse web_v4 collision geoms; strip all colored/visual geom from field XML."""
    tree = ET.parse(FIELD_XML)
    room = tree.find(".//body[@name='nuwa_rule_field']")
    assert room is not None
    removed_vis = 0
    # web arena.js puts the stone pedestal at z=-4.25 (MuJoCo y=+4.25) and the
    # ball at y=4.25; the generated field XML had 4.0.  Align collisions to the
    # original web scene so the dynamic ball is supported.
    for body in room.iter():
        if body.tag == "body" and (body.get("name") or "").startswith("field_stone_pedestal"):
            pos = [float(x) for x in (body.get("pos") or "0 0 0").split()]
            pos[1] += 0.25
            body.set("pos", " ".join(str(x) for x in pos))
    for body in room.iter():
        if body.tag != "body":
            continue
        for ch in list(body):
            if ch.tag == "geom":
                if ch.get("contype") == "0" or ch.get("group") == "2":
                    body.remove(ch); removed_vis += 1
                else:
                    # collision-only: keep contacts, hide from render (renderers set geomgroup[3]=0)
                    ch.set("group", "3")
                    ch.attrib.pop("rgba", None)
    return ET.tostring(room, encoding="unicode")


def arena_visual_xml():
    assets, geoms, stats = arena_assets_and_geoms()
    return assets, f'<body name="web_arena_visual">{geoms}</body>', stats
