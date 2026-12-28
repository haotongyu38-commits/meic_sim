#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Preview of WIP left/right center lead-screw wheel pair (geometry only, NOT stair acceptance)."""
import math, sys, subprocess
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from physim.competition import load_scene_model, scene_option
from physim.paths import ensure_meic_livo; ensure_meic_livo()
from meic_livo.stairs import load_steps

OUT = ROOT / "artifacts/screw-center-preview-20261228"
W, H = 1280, 720
def fnt(s):
    for p in ("/System/Library/Fonts/Hiragino Sans GB.ttc", "/System/Library/Fonts/STHeiti Medium.ttc"):
        if Path(p).exists():
            try: return ImageFont.truetype(p, s)
            except Exception: pass
    return ImageFont.load_default()

route = load_steps(ROOT / "meic_livo/ros/meic_livo/config/stairs.nuwa_v4_red_entry.yaml", "entry", training=True)
s0 = -1.0
xy = route.origin[:2] + route.axes.T @ np.array([s0, 0.0]); heading = float(route.heading)
m = load_scene_model(spawn=(float(xy[0]), float(xy[1]), heading)); d = mj.MjData(m); mj.mj_forward(m, d)
aid = lambda jn: next(i for i in range(m.nu) if int(m.actuator_trnid[i, 0]) == m.joint(jn).id)
base = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "base")
# set base pose exactly at staging
d.qpos[:7] = [xy[0], xy[1], .121, math.cos(heading/2), 0, 0, math.sin(heading/2)]; d.qvel[:] = 0
for i in range(4): d.ctrl[2*i]=0; d.ctrl[2*i+1]=0
rnd = mj.Renderer(m, height=H, width=W); cam = mj.MjvCamera(); cam.type = mj.mjtCamera.mjCAMERA_FREE
cam.lookat[:] = [float(xy[0]), float(xy[1]), 0.24]; cam.distance = 2.35; cam.azimuth = 160.0; cam.elevation = -12.0
opt = scene_option(); rec = OUT / "center_screw_preview.mp4"
proc = subprocess.Popen(["ffmpeg","-y","-loglevel","error","-f","rawvideo","-pix_fmt","rgb24","-s",f"{W}x{H}","-r","10","-i","-","-an","-c:v","libx264","-preset","fast","-crf","20","-pix_fmt","yuv420p","-movflags","+faststart",str(rec)], stdin=subprocess.PIPE)
def put(im):
    if isinstance(im, Image.Image): im = np.asarray(im.convert("RGB"), dtype=np.uint8)
    proc.stdin.write(im.tobytes())

def frame(q):
    for cs in ("left", "right"):
        jid = m.joint("climb_"+cs+"_joint").id; adr = int(m.jnt_qposadr[jid]); d.qpos[adr] = q; d.ctrl[aid("climb_"+cs+"_joint")] = q
    # geometry-only display: raise base with q so the two centre wheels stay visible above the floor.
    d.qpos[2] = .121 + .55 * q
    mj.mj_forward(m, d)
    rnd.update_scene(d, camera=cam, scene_option=opt); im = Image.fromarray(rnd.render().copy()); dr = ImageDraw.Draw(im)
    dr.rectangle((0,0,W,78), fill=(8,14,24)); dr.rectangle((0,H-112,W,H), fill=(8,14,24))
    dr.text((18,10), "WIP 预览 · 左右中置丝杆轮对（几何）", font=fnt(28), fill=(238,246,255))
    dr.text((18,46), "中轮：x=0, y=±0.17 m · r=0.10 m · slide 0–0.70 m · 4 原轮 + 2 中轮；纯几何展示（显示时按 q 抬高 base），不是上台阶验收", font=fnt(18), fill=(147,197,253))
    dr.text((18,H-96), f"中轮竖直滑台 q = {q:.2f} m（丝杆/滑台行程 0–0.70 m）；q=0 收起，q 增大向下顶", font=fnt(21), fill=(251,191,36))
    dr.text((18,H-62), "当前物理 gait 未通过：顶起时中轮/台阶边缘碰撞、四轮跨级落稳尚未实现 → 不登记 stairs PASS", font=fnt(20), fill=(251,191,36))
    dr.text((18,H-28), "commit af868a2 · 详见 docs/REWORK.md", font=fnt(15), fill=(148,163,184))
    return im
# 0.8s retracted, ramp up 1.8s, hold 1s, back down 1.8s, hold 0.8s
for _ in range(8): put(frame(0.0))
for k in range(1,19):
    q = 0.55 * k / 18
    put(frame(q)); put(frame(q))
for _ in range(10): put(frame(0.55))
for k in range(17,-1,-1):
    q = 0.55 * k / 18
    put(frame(q)); put(frame(q))
for _ in range(8): put(frame(0.0))
# still frames 0 and .55
im0 = frame(0.0); im55 = frame(0.55); im0.save(OUT/"retracted_q0.png"); im55.save(OUT/"extended_q055.png")
proc.stdin.close(); rc = proc.wait(); rnd.close(); print("video rc",rc,"->",rec)
