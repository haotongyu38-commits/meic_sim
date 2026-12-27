"""Render measured MuJoCo states from ramp_mujoco.py --output. No ROS or hardware."""
import argparse
from functools import lru_cache
import json
import math
from pathlib import Path
import subprocess

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from ramp_mujoco import ANGLE, CASES, RISE, RUN, scene

NIGHT, INK, MUTED, AQUA, AMBER, CORAL = "#0a1423", "#f1f6ff", "#a7bcd0", "#5be8d0", "#ffd36e", "#ff8069"
CLIPS = {
    "loaded": ("上坡", "51 kg · 横向定位偏差 18 mm · 指令延迟 100 ms"),
    "disturbance": ("下坡", "训练模式 · 坡中施加 160 N 侧向力，持续 0.18 s"),
    "slide": ("侧滑停车", "训练模式 · 坡中施加 215 N 侧向力，持续 0.18 s"),
    "gap": ("缺边停车", "坡面一侧缺失 45 cm · 检查前方支撑"),
}
PHASE = {"WAIT": "等待坡面观测", "ALIGN": "入口对正", "TRACK": "沿中线行驶",
         "SETTLE": "确认停稳", "DONE": "全车离坡并停稳", "FAULT": "锁定停车"}


@lru_cache(maxsize=24)
def font(size, bold):
    style = "Bold" if bold else "Regular"
    return ImageFont.truetype(f"/usr/share/fonts/opentype/noto/NotoSansCJK-{style}.ttc", size, index=2)


def model_for_display(case):
    # Visual geometry is added only during replay, after simulation has finished.
    xml = scene(case)
    xml = xml.replace('<worldbody>', '''<visual>
      <global offwidth="920" offheight="376"/>
      <quality offsamples="2"/>
      <headlight ambient=".55 .55 .6" diffuse=".68 .68 .7" specular=".10 .10 .10"/>
    </visual><worldbody>''')
    accent = ""
    for a, b, ang in [(-1., 0., 0.), (0., RUN, ANGLE), (RUN, RUN+1., 0.)]:
        x = .5*(a+b)
        z = RISE*np.clip(x/RUN, 0., 1.)+.004
        for y in [0., -.49, .49]:
            if y > 0 and case.fault == 'missing_edge' and ang:
                continue
            color = ".12 .95 .86" if y == 0 else ".98 .42 .30"
            accent += (f'<geom type="box" pos="{x} {y} {z}" euler="0 {-ang} 0" '
                       f'size="{.5*(b-a)/math.cos(ang)} .012 .002" rgba="{color} 1"/>')
    xml = xml.replace('<body name="base">', accent+'<body name="base">')
    xml = xml.replace('<freejoint/>', '''<freejoint/>
        <geom type="box" pos="0 0 .07" size=".21 .175 .032" mass="0" rgba=".07 .21 .34 1"/>
        <geom type="box" pos=".265 0 .06" size=".023 .22 .012" mass="0" rgba=".15 1 .85 1"/>
        <geom type="cylinder" pos=".255 0 .105" size=".034 .024" mass="0" rgba=".83 .91 .96 1"/>''')
    xml = xml.replace('group="0"', 'group="0" rgba=".24 .36 .49 1"')
    xml = xml.replace('size=".298 .25 .036"', 'size=".298 .25 .036" rgba=".95 .59 .13 1"')
    xml = xml.replace('type="sphere"', 'type="sphere" rgba=".09 .15 .23 1"')
    return mj.MjModel.from_xml_string(xml)


def compose(frame, case, row, index):
    t, s, y, _, hx, hy, vx = row[:7]
    phase, reason = row[10:12]
    title, subtitle = CLIPS[case.name]
    img = Image.new("RGB", (1280, 720), NIGHT)
    d = ImageDraw.Draw(img)

    def label(x, y, txt, size, color=INK, bold=False):
        d.text((x, y), txt, font=font(size, bold), fill=color, anchor="lm")

    label(36, 35, f"0{index}    {title}", 30, INK, True)
    label(288, 36, subtitle, 21, MUTED)
    label(1040, 36, f"仿真 {t:05.2f} s    3×", 21, AQUA)
    frame[~frame.any(axis=2)] = (15, 30, 48)
    img.paste(Image.fromarray(frame), (30, 75))
    d.rounded_rectangle((968, 75, 1248, 451), 16, fill="#13263a")
    label(990, 112, PHASE[phase], 24, CORAL if phase == "FAULT" else AQUA, True)
    if reason and phase == "FAULT":
        label(990, 146, "侧滑或超速" if case.name == "slide" else "前方缺少支撑", 19, CORAL)
    for j, (name, number) in enumerate([("纵向速度", f"{vx:.2f} m/s"),
            ("中心偏差", f"{1000*y:+.1f} mm"), ("车身至坡道侧边线", f"{1000*(.50-abs(y)-hy):.0f} mm")]):
        label(990, 184+85*j, name, 18, MUTED)
        label(990, 219+85*j, number, 28, INK, True)

    # Horizontal view is in field coordinates. Draw the measured projected envelope.
    top, bottom, centre = 464, 644, 554
    x0, scale = 145, 180
    def at(x):
        return int(x0+(x+1.)*scale)
    d.rectangle((at(-1), top, at(RUN+1), bottom), fill="#24415a")
    d.rectangle((at(0), top, at(RUN), bottom), fill="#1b334c")
    d.line((at(0), top, at(0), bottom), MUTED, 2)
    d.line((at(RUN), top, at(RUN), bottom), MUTED, 2)
    for yline in (top, bottom):
        d.line((at(-1), yline, at(RUN+1), yline), CORAL, 3)
    if case.fault == "missing_edge":
        d.rectangle((at(1.65), top, at(2.1), centre-.12*scale), fill=NIGHT, outline=CORAL, width=3)
    for a in range(at(-1), at(RUN+1)-16, 27):
        d.line((a, centre, a+16, centre), AQUA, 3)
    x = at(RUN-s if case.down else s)
    cy = centre + int((1 if case.down else -1)*y*scale)
    d.rectangle((x-hx*scale, cy-hy*scale, x+hx*scale, cy+hy*scale), fill="#916328", outline=AMBER, width=3)
    sign = -1 if case.down else 1
    d.polygon([(x+sign*15,cy), (x-sign*10,cy-13), (x-sign*10,cy+13)], fill=INK)
    label(145, 665, "低位平台", 18, MUTED)
    label(600, 665, "坡道中线", 18, AQUA)
    label(1060, 665, "高位平台", 18, MUTED)
    label(36, 696, "MEIC   /   MuJoCo 四舵轮仿真     ·     示例车 620 × 540 mm     ·     下视点云与主动驻坡     ·     非实车数据", 17, MUTED)
    return img


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("movie", type=Path)
    parser.add_argument("--still", action="store_true")
    args = parser.parse_args()
    video = None
    if not args.still:
        video = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
                                  "-s", "1280x720", "-r", "25", "-i", "-", "-an", "-vcodec", "libx264",
                                  "-crf", "18", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(args.movie)],
                                 stdin=subprocess.PIPE)
    try:
        for index, name in enumerate(CLIPS, 1):
            data = json.loads((args.folder / (name+".json")).read_text())
            case = next(c for c in CASES if c.name == name)
            model = model_for_display(case)
            state = mj.MjData(model)
            camera = mj.MjvCamera()
            camera.lookat[:] = [RUN/2, 0., RISE/2]
            camera.azimuth, camera.elevation, camera.distance = 91., -25., 3.48
            with mj.Renderer(model, height=376, width=920) as renderer:
                for row in ([data[len(data)//2]] if args.still else data[::6]):
                    state.qpos[:] = row[12]
                    mj.mj_forward(model, state)
                    renderer.update_scene(state, camera=camera)
                    frame = compose(renderer.render(), case, row, index)
                    if args.still:
                        frame.save(args.movie)
                        return
                    video.stdin.write(frame.tobytes())
            print(name, flush=True)
    finally:
        if video:
            video.stdin.close()
            if video.wait():
                raise RuntimeError("ffmpeg failed")


if __name__ == "__main__":
    main()
