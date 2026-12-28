#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P06：从 config/field.yaml 生成网页逻辑地形（Nuwa-R1/src/field.generated.js）与
MuJoCo 碰撞/可视几何（nuwa_go2_field.xml）。

本脚本只实现 active=web_v4 的生成；xml_field_baked 是保留的旧 XML 对照
（nuwa_go2_field.xml_field_baked.xml），不把它当作已经核准、也不混合成绩。
"""
from __future__ import annotations

import argparse
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from physim.field_config import load_field, active_profile  # noqa: E402

XML = ROOT / "nuwa_robotics/mujoco/nuwa_go2_field.xml"
LEGACY = ROOT / "nuwa_robotics/mujoco/nuwa_go2_field.xml_field_baked.xml"
JS_OUT = ROOT / "Nuwa-R1/src/field.generated.js"


def set_geom_size(geom, sx, sy, sz):
    geom.set("size", f"{sx:.6f} {sy:.6f} {sz:.6f}")


def apply_web_v4(cfg):
    prof = active_profile(cfg)
    g = prof["geometry"]
    tree = ET.parse(LEGACY if LEGACY.is_file() else XML)
    root = tree.getroot()
    room = root.find(".//body[@name='nuwa_rule_field']")
    if room is None:
        raise SystemExit("找不到 nuwa_rule_field")

    # 1) 两级平台：web_v4 的 L2 是中心 3x3、顶 0.9；L1 是 6x6、顶 0.6（由现有 solid 提供）
    l1, l2 = g["l1"], g["l2"]
    for side, name in (("red", "field_l1_red_solid"), ("blue", "field_l1_blue_solid")):
        b = room.find(f"./body[@name='{name}']")
        if b is not None:
            b.set("pos", f"{-1.5 if side == 'red' else 1.5:.6f} 0.0 {l1['top'] / 2:.6f}")
            for geom in b.findall("geom"):
                set_geom_size(geom, l1["half_extent"] / 2, l1["half_extent"], l1["top"] / 2)
    b = room.find("./body[@name='field_l2_solid']")
    if b is not None:
        b.set("pos", f"0.0 0.0 {l2['top'] - l2['top'] / 2:.6f}")
        for geom in b.findall("geom"):
            set_geom_size(geom, l2["half_extent"], l2["half_extent"], l2["top"] / 2)

    # 2) 入口三级踏面：按 web_v4 的 band 生成（z 为 web 坐标，MuJoCo y=-z）
    stairs = g["stairs"]
    for side, sx in (("red", -3.5), ("blue", 3.5)):
        for i, band in enumerate(stairs, start=1):
            b = room.find(f"./body[@name='field_{side}_ground_step_{i}_solid']")
            if b is None:
                continue
            top = float(band["top"])
            yc = -(float(band["z_from"]) + float(band["z_to"])) / 2.0
            hy = (float(band["z_to"]) - float(band["z_from"])) / 2.0
            b.set("pos", f"{sx:.6f} {yc:.6f} {top / 2:.6f}")
            for geom in b.findall("geom"):
                set_geom_size(geom, 0.5, hy, top / 2)

    # 3) 坡道：中心 y/z 由 (z0,z1,top) 推出来；角度由坡面实际长度与升量得到。
    ramp = g["ramp"]
    run = float(ramp["z1"]) - float(ramp["z0"])
    rise = float(ramp["top"])
    theta = math.atan2(rise, run)
    half = math.hypot(run / 2.0, rise / 2.0)
    yc = -(float(ramp["z0"]) + float(ramp["z1"])) / 2.0
    top_center = rise * 0.5
    for side, sx in (("red", -3.5), ("blue", 3.5)):
        b = room.find(f"./body[@name='field_{side}_ramp_solid']")
        if b is None:
            raise SystemExit(f"缺少 field_{side}_ramp_solid")
        geom = b.find("geom[@name='%s_ramp_solid_collision_0']" % side)
        thickness = float(geom.get("size").split()[2]) if geom is not None else 0.06
        # This is the box center. Its rotated top face is offset +sin(theta)
        # in world Y. Without compensation there is a notch before the deck.
        body_y = yc - thickness * math.sin(theta)
        b.set("pos", f"{sx:.6f} {body_y:.6f} {top_center - thickness * math.cos(theta):.6f}")
        b.set("euler", f"{-theta:.6f} 0.0 0.0")
        for gm in b.findall("geom"):
            sz = gm.get("size").split()
            set_geom_size(gm, float(sz[0]), half, thickness)
        # wedge：和 ramp 同步平移，保持原相对位置（视觉/碰撞的填充楔块）
        w = room.find(f"./body[@name='field_{side}_ramp_solid_wedge']")
        if w is not None:
            orig_ramp_y, orig_ramp_z = 1.25, 0.239125
            orig_wedge_y, orig_wedge_z = 1.302379, -0.06645
            w.set("pos", f"{sx:.6f} {body_y + (orig_wedge_y - orig_ramp_y):.6f} "
                          f"{top_center - thickness * math.cos(theta) + (orig_wedge_z - orig_ramp_z):.6f}")
            w.set("euler", f"{-theta:.6f} 0.0 0.0")
            for gm in w.findall("geom"):
                sz = gm.get("size").split()
                set_geom_size(gm, float(sz[0]), half, float(sz[2]))

    # 4) 交接区平台（top=0.6）在 web_v4 覆盖 z=0.8..1.8 的整段通道；
    #    原 XML 的 1m 平台在 z=0.5..1.5，会盖住未到顶的坡道（z .5..0.8 高度<0.6）。
    plateau_z0 = float(ramp["z1"]) - 0.001  # 1mm 交叠，消除边界射线的浮点歧义
    plateau_z1 = float(stairs[0]["z_from"])
    for side, sx in (("red", -3.5), ("blue", 3.5)):
        b = room.find(f"./body[@name='field_{side}_transfer_solid']")
        if b is not None:
            yc = -(plateau_z0 + plateau_z1) / 2.0
            hy = (plateau_z1 - plateau_z0) / 2.0
            top = float(l1["top"])
            b.set("pos", f"{sx:.6f} {yc:.6f} {top / 2:.6f}")
            for geom in b.findall("geom"):
                sz = geom.get("size").split()
                set_geom_size(geom, float(sz[0]), hy, top / 2)

    # 5) web_v4 没有 L1→L2 中间踏面：删除两个 step body（可视+碰撞）
    for b in list(room.findall("./body")):
        if (b.get("name") or "").endswith("_l2_step_solid"):
            room.remove(b)

    ET.indent(tree, space="  ")
    tree.write(XML, encoding="utf-8", xml_declaration=False)
    return prof


def write_js(prof):
    g = prof["geometry"]
    stairs = g["stairs"]
    js = f"""// 由 scripts/generate_field.py 从 config/field.yaml 生成，请勿手改。
// profile = {prof['field_id']} · status = {prof['status']}
// 来源: {prof['source']}
// 注意：该剖面未经组委会有效规则/图纸核准，只是 c8f760e 继承值。
export const FIELD_PROFILE = {prof['field_id']!r}
export const FIELD_STATUS = {prof['status']!r}
export const FIELD_SOURCE = {prof['source']!r}

export function heightAt(x, z) {{
  const ax = Math.abs(x), az = Math.abs(z)
  if (ax <= {g['l2']['half_extent']} && az <= {g['l2']['half_extent']}) return {g['l2']['top']}
  if (ax <= {g['l1']['half_extent']} && az <= {g['l1']['half_extent']}) return {g['l1']['top']}
  if (!(ax >= {g['lanes']['x_min']} && ax <= {g['lanes']['x_max']} && az <= {g['lanes']['half_length']})) return 0
  if (z < {g['ramp']['z1']}) return {g['ramp']['top']} * ((z - ({g['ramp']['z0']})) / {g['ramp']['z1'] - g['ramp']['z0']})
  if (z <= {stairs[0]['z_from']}) return {g['l1']['top']}
"""
    for b in stairs:
        js += f"  if (z <= {b['z_to']}) return {b['top']}\n"
    js += "  return 0\n}\n"
    JS_OUT.write_text(js, encoding="utf-8")
    return JS_OUT


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="只检查生成结果是否已是最新")
    args = ap.parse_args()
    cfg = load_field()
    if cfg["active"] != "web_v4":
        raise SystemExit("当前生成器只支持 active=web_v4；xml_field_baked 是保留的原 XML 对照，"
                         "不能作为生成源混用。")
    prof = apply_web_v4(cfg)
    js = write_js(prof)
    print(f"[field] active={cfg['active']} field_id={prof['field_id']} status={prof['status']}")
    print(f"[field] xml={XML}")
    print(f"[field] js={js}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
