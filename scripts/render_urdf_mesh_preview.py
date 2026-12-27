#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Render the mesh-accurate BR URDF appearance with MuJoCo (mesh manifest -> MJCF demo).

MuJoCo's URDF parser ignores <visual> elements, so this builds a small viewer MJCF from
models/nuwa_r1_v4/mesh_manifest.json (the same meshes referenced by robots/br_nuwa_v4.urdf).
"""
from pathlib import Path
import json, math
import numpy as np
import mujoco as mj
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]


def build_preview_xml(manifest_path=None):
    mp = Path(manifest_path) if manifest_path else ROOT / "models/nuwa_r1_v4/mesh_manifest.json"
    man = json.loads(mp.read_text())
    assets = []
    geoms = []
    file_index = {}
    for link, ld in man["links"].items():
        for g in ld["groups"]:
            f = ROOT / g["mesh"]
            ref = f.as_posix()
            idx = file_index.get(ref)
            if idx is None:
                idx = len(file_index)
                file_index[ref] = idx
                assets.append(f'<mesh name="m{idx}" file="{ref}"/>')
                rgb = [int(g["color_hex"][i:i+2], 16) / 255 for i in (0, 2, 4)]
                assets.append(f'<material name="mat{idx}" rgba="{rgb[0]:.5f} {rgb[1]:.5f} {rgb[2]:.5f} 1"/>')
            geom_attrs = f'type="mesh" mesh="m{idx}" material="mat{idx}" contype="0" conaffinity="0" group="2"'
            if link == "base_link":
                geoms.append(f'<geom {geom_attrs}/>')
            else:
                # steer_*/wheel_* link frames are at hub centres, same as URDF joints.
                parts = link.split("_")
                side = parts[1] + "_" + parts[2]
                x, y = {"front_left": (0.21, 0.21), "front_right": (0.21, -0.21),
                        "rear_left": (-0.21, 0.21), "rear_right": (-0.21, -0.21)}[side]
                geoms.append(f'<geom {geom_attrs} pos="{x} {y} {0.054 - 0.121}"/>')
    return '<mujoco>\n<compiler angle="radian"/>\n<visual><global offwidth="1280" offheight="900"/><headlight active="1" ambient=".35 .35 .35" diffuse=".75 .75 .75" specular=".05 .05 .05"/></visual>\n<asset>' + ''.join(assets) + '</asset>\n<worldbody>\n' + '<geom type="plane" size="3 3 .1" rgba=".5 .55 .6 1"/>\n' + f'<body name="br_preview" pos="0 0 0.121">\n' + ''.join(geoms) + '</body>\n<light pos="2 -2 3" dir="-1 1 -1" diffuse=".8 .8 .8"/>\n</worldbody>\n</mujoco>'


def render(out: Path, width=1280, height=900, lookat=(0, 0, 0.26), distance=1.7,
           azimuth=140.0, elevation=-18.0):
    xml = build_preview_xml()
    m = mj.MjModel.from_xml_string(xml)
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    r = mj.Renderer(m, height=height, width=width)
    cam = mj.MjvCamera()
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = lookat
    cam.distance = distance
    cam.azimuth = azimuth
    cam.elevation = elevation
    r.update_scene(d, camera=cam)
    img = r.render()
    r.close()
    Image.fromarray(img).save(out)
    return out, img


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "artifacts/demo-match/urdf_br_mesh_preview.png"))
    a = ap.parse_args()
    p, img = render(Path(a.out))
    print(p, img.shape)
