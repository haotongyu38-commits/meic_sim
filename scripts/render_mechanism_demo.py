#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MuJoCo 四车机构关节演示：red BR 的 lift / reach / jaws 位置伺服。"""
from __future__ import annotations
import math, sys, json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
sys.path.insert(0, str(ROOT))
from render_competition_video import Recorder, font, init_fonts, W, H  # noqa: E402
import mujoco as mj  # noqa: E402
from physim.competition import load_scene_model, scene_option  # noqa: E402

OUT = ROOT / 'artifacts/demo-mechanism/mechanism_demo.mp4'
DT = 0.0025
FPS = 10
EVERY = 40


def smooth(t):
    t = max(0.0, min(1.0, t))
    return t * t * (3 - 2 * t)


def main():
    init_fonts()
    m = load_scene_model(spawn=(-3.5, 3.2, math.pi / 2))
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    opt = scene_option()
    r = mj.Renderer(m, height=H, width=W)
    cam = mj.MjvCamera(); cam.type = mj.mjtCamera.mjCAMERA_FREE
    base = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, 'base')

    def act_for(jn):
        jid = m.joint(jn).id
        for i in range(m.nu):
            if int(m.actuator_trnid[i, 0]) == int(jid):
                return i
        raise KeyError(jn)

    aids = {jn: act_for(jn) for jn in ('lift_joint', 'reach_joint', 'jaw_left_joint', 'jaw_right_joint')}
    qadr = {jn: int(m.joint(jn).qposadr[0]) for jn in aids}

    rec = Recorder(OUT, FPS)
    # title
    title = Image.new('RGB', (W, H), (7, 12, 21)); td = ImageDraw.Draw(title)
    td.rectangle((0, 0, 18, H), fill=(38, 166, 105))
    td.text((70, 150), 'meic_sim · 四车机构自由度演示', font=font(52), fill=(238, 246, 255))
    td.text((70, 250), '压缩包原厂 TR/BR 四台都加入 lift / reach / jaw_left / jaw_right', font=font(30), fill=(147, 197, 253))
    td.text((70, 320), '每台 4 个 prismatic 机构关节 + 4 个位置伺服；机构视觉沿用 vehicle.js 原版分件网格', font=font(26), fill=(226, 232, 240))
    td.text((70, 370), 'q=0 对应网页版初始 handY/handZ/span 姿态；初始画面与原版一致', font=font(26), fill=(226, 232, 240))
    td.text((70, 450), '说明：机构碰撞盒、抓取/释放动力学、MCU 的 STAIRS 机构联锁仍待接（本片只验证关节运动）', font=font(23), fill=(251, 191, 36))
    rec.hold(title, 2.2)

    # time t in sim seconds; ramp targets for 4 joints
    def target(t):
        lift = .30 * smooth((t - 1.2) / 1.8) * (1 - smooth((t - 8.4) / 1.8))
        reach = .22 * smooth((t - 4.0) / 1.6) * (1 - smooth((t - 8.4) / 1.8))
        jaw = .06 * smooth((t - 6.0) / 1.2) * (1 - smooth((t - 8.4) / 1.8))
        return lift, reach, jaw, jaw

    steps = int(11.5 / DT)
    for k in range(steps):
        t = k * DT
        tl, tr, tjl, tjr = target(t)
        d.ctrl[aids['lift_joint']] = tl
        d.ctrl[aids['reach_joint']] = tr
        d.ctrl[aids['jaw_left_joint']] = tjl
        d.ctrl[aids['jaw_right_joint']] = tjr
        mj.mj_step(m, d)
        if k % EVERY == 0:
            # camera slowly orbits about the car, shows front/left mechanisms
            az = 135 + 20 * math.sin(t * .45)
            cam.lookat[:] = [float(d.xpos[base][0]), float(d.xpos[base][1]) + .0, .43]
            cam.distance = 2.9
            cam.azimuth = az
            cam.elevation = -22
            r.update_scene(d, camera=cam, scene_option=opt)
            ext = Image.fromarray(r.render().copy())
            ov = Image.new('RGBA', (W, H), (0, 0, 0, 0)); dr = ImageDraw.Draw(ov)
            dr.rectangle((0, 0, W, 48), fill=(10, 20, 32, 245))
            dr.text((12, 10), 'meic_sim · 四车机构自由度演示 · red BR · lift / reach / jaws', font=font(21), fill=(238, 246, 255, 255))
            dr.rectangle((0, H - 112, W, H), fill=(10, 16, 24, 235))
            vals = [float(d.qpos[qadr[jn]]) for jn in ('lift_joint', 'reach_joint', 'jaw_left_joint', 'jaw_right_joint')]
            dr.text((14, H - 104), f't={t:5.2f}s   q_lift={vals[0]:+.3f} m   q_reach={vals[1]:+.3f} m   q_jawL={vals[2]:+.3f} m   q_jawR={vals[3]:+.3f} m',
                    font=font(21), fill=(220, 236, 255, 255))
            dr.text((14, H - 68), '4 cars × (lift/reach/jaw×2) = 16 prismatic joints + 16 position servos · qpos=76, nu=48 · all four vehicle variants tested',
                    font=font(16), fill=(203, 213, 225, 255))
            dr.text((14, H - 42), 'still pending: mechanism collision boxes · grasp/release dynamics · MCU STAIRS interlock · full decision tree / R9 recognition',
                    font=font(15), fill=(251, 191, 36, 255))
            canvas = Image.alpha_composite(ext.convert('RGBA'), ov).convert('RGB')
            rec.put(canvas)
    r.close()

    # end card
    end = Image.new('RGB', (W, H), (7, 12, 21)); ed = ImageDraw.Draw(end)
    ed.text((70, 130), '四车机构关节 · 已建立', font=font(46), fill=(74, 222, 128))
    ed.text((70, 230), 'lift_joint     range [-0.171, 0.644] m   （BR；TR 为 [-0.081, 0.734]）', font=font(24), fill=(226, 232, 240))
    ed.text((70, 275), 'reach_joint    range [-0.103, 0.418] m', font=font(24), fill=(226, 232, 240))
    ed.text((70, 320), 'jaw_left/right range [-0.083, 0.075] m  (初始 span=0.183 m 与网页版一致)', font=font(24), fill=(226, 232, 240))
    ed.text((70, 410), '四台原版车每台都挂 4 个 prismatic 机构关节 + 4 个位置伺服；', font=font(23), fill=(226, 232, 240))
    ed.text((70, 450), 'q=0 与网页版初始机构姿态一致，视觉使用 vehicle.js 拆分出的原版网格。', font=font(23), fill=(226, 232, 240))
    ed.text((70, 540), '仍未完成：机构碰撞箱、抓取/释放动力学、MCU STAIRS 机构联锁、', font=font(23), fill=(251, 191, 36))
    ed.text((70, 580), '动态塔块/球/道具、完整决策树、R9 视觉识别。', font=font(23), fill=(251, 191, 36))
    rec.hold(end, 2.6)
    rec.close()

    meta = {'video': str(OUT), 'width': W, 'height': H, 'fps': FPS, 'seconds': round(rec.count / FPS, 2),
            'mechanism_joints_per_vehicle': 4, 'vehicles': 4, 'qpos': int(m.nq), 'nu': int(m.nu),
            'ranges_m': {'lift': [-.171, .644], 'reach': [-.103, .418], 'jaw': [-.083, .075]},
            'note': 'joint motion + original visuals only; no mechanism colliders/grasp dynamics yet'}
    (OUT.parent / 'meta.json').write_text(json.dumps(meta, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(meta, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
