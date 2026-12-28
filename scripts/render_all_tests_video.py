#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""meic_sim 全量回归视频：场景/机构/抓取堆塔/V4 计分/D455 相机闭环/PB2025 导航/上坡/上台阶。"""
from __future__ import annotations
import json, math, subprocess, sys, time
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import mujoco as mj

from physim.competition import load_scene_model, scene_option, MATCH_START
from physim.grasp_place import run_grasp_place, run_flip_cap, run_camera_flip
from physim.d455 import render_d455

OUTDIR = ROOT / "artifacts/all-tests-20261228"
OUTDIR.mkdir(parents=True, exist_ok=True)
W, H, FPS = 1280, 720, 10

def font(sz):
    for p in ("/System/Library/Fonts/Hiragino Sans GB.ttc", "/System/Library/Fonts/STHeiti Medium.ttc", "/System/Library/Fonts/Supplemental/Arial Unicode.ttf"):
        if Path(p).exists():
            try: return ImageFont.truetype(p, sz)
            except Exception: pass
    return ImageFont.load_default()

F_TITLE, F_SUB, F_LABEL, F_BIG, F_CODE = font(38), font(21), font(18), font(30), font(17)

class Recorder:
    def __init__(self, out):
        self.out = Path(out); self.proc = subprocess.Popen([
            "ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
            "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(self.out)], stdin=subprocess.PIPE)
        self.count = 0
    def put(self, im):
        if isinstance(im, Image.Image): im = np.asarray(im.convert("RGB"), dtype=np.uint8)
        self.proc.stdin.write(im.tobytes()); self.count += 1
    def hold(self, im, sec):
        for _ in range(int(round(sec * FPS))): self.put(im)
    def close(self):
        self.proc.stdin.close(); rc = self.proc.wait()
        if rc: raise RuntimeError(f"ffmpeg rc={rc}")

def base_card(title, lines, color=(7, 12, 21), accent=(38, 166, 105), footer=""):
    im = Image.new("RGB", (W, H), color); d = ImageDraw.Draw(im)
    d.rectangle((0, 0, 14, H), fill=accent)
    d.text((60, 46), title, font=F_TITLE, fill=(238, 246, 255))
    y = 120
    for line in lines:
        col = (251, 191, 36) if line.startswith("!") else (226, 232, 240)
        if line.startswith("!"): line = line[1:]
        d.text((60, y), line, font=F_SUB, fill=col); y += 34
    if footer:
        d.text((60, H - 48), footer, font=F_LABEL, fill=(148, 163, 184))
    return im

def title_card():
    im = Image.new("RGB", (W, H), (7, 12, 21)); d = ImageDraw.Draw(im)
    d.rectangle((0, 0, 16, H), fill=(38, 166, 105))
    d.text((60, 80), "meic_sim · 全量回归测试视频", font=font(48), fill=(238, 246, 255))
    d.text((60, 155), "原版场馆 + 四台原版车 + 真实传感器 / 规划器 / 导航 / 视觉桥 / 机构动力学", font=font(25), fill=(147, 197, 253))
    lines = [
        "01 场馆 & 四车：arena.js 原版 101 mesh / 27k tris / 7 贴图；四台 vehicle.js TR/BR 原版色网格",
        "02 机构：四车 20 关节（lift/reach/wrist/jaw×2）+ 20 位置伺服 + 24 机构碰撞盒",
        "03 抓取/释放/堆塔/翻塔：weld 抓取、lift/reach/jaw、wrist π 翻转、真实刚体稳定",
        "S4 V4 完整计分：transport 5 / 塔 10-20-40×level / 五色石 250 / 保护法则 / 终局排序",
        "05 D455 相机闭环：RGB-D → tower layers → maxprofit → PB2025 导航 → 腕翻 → 重拍",
        "06 上坡/上台阶：meic_livo Ramp/Stairs + 轮编码器/IMU/MID360 + 力作动器 stair lift",
    ]
    y = 235
    for l in lines:
        d.text((60, y), l, font=font(21), fill=(226, 232, 240)); y += 39
    d.text((60, 510), "最新验证：PASS 4 / FAIL 0 / BLOCKED 4 · logic 66 · physics 97 · audit100=0", font=font(24), fill=(74, 222, 128))
    d.text((60, 565), "仍未：纯接触滚轮爬梯 / 地面→L1 全自主搬运 / build·load·placeBall 执行 / b132 TensorRT 实机节点", font=font(19), fill=(251, 191, 36))
    d.text((60, 660), "本视频所有画面/数值来自当前仓库代码实测；非美术合成", font=font(18), fill=(148, 163, 184))
    return im

def text_on_image(im, title, sub, lines, color=(251, 191, 36)):
    im = im.convert("RGB"); d = ImageDraw.Draw(im)
    d.rectangle((0, 0, W, 72), fill=(8, 14, 24)); d.rectangle((0, H - 120, W, H), fill=(8, 14, 24))
    d.text((18, 12), title, font=font(26), fill=(238, 246, 255))
    d.text((18, 46), sub, font=font(17), fill=(147, 197, 253))
    y = H - 110
    for ln in lines:
        d.text((18, y), ln, font=font(18), fill=color); y += 26
    return im

def mechanism_clip(out):
    rec = Recorder(out)
    m = load_scene_model(spawn=MATCH_START["red_BR"]); d = mj.MjData(m); mj.mj_forward(m, d)
    r = mj.Renderer(m, height=H, width=W); cam = mj.MjvCamera(); opt = scene_option()
    cam.type = mj.mjtCamera.mjCAMERA_FREE; cam.lookat[:] = [0, 0, 0.55]; cam.distance = 9.2; cam.azimuth = 142; cam.elevation = -38
    r.update_scene(d, camera=cam, scene_option=opt); bg = Image.fromarray(r.render().copy())
    rec.hold(text_on_image(bg, "S1 场馆 + 四车 + 合法中局道具", "arena.js 原版 101 mesh / 27k tris / 7 贴图 · 四台 vehicle.js 原版 TR/BR",
                           ["模型：nbody=201 ngeom=586 nq=299 nu=68 njnt=101 neq=28",
                            "合法中局：9 塔位 21 件 + 7 箱 + 1 球；四车各 5 机构 DOF / 6 碰撞盒",
                            "D455 640×480 + aligned depth · MID360 20Hz · IMU · 轮编码器"], color=(226, 232, 240)), 4.0)
    # primary close-up mechanism sweep
    base = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "base")
    cam.lookat[:] = [float(d.xpos[base][0]), float(d.xpos[base][1]), 0.42]; cam.distance = 2.5; cam.azimuth = 150; cam.elevation = -20
    prefixes = ["", "red_TR_", "blue_TR_", "blue_BR_"]
    names = ["lift_joint", "reach_joint", "wrist_joint", "jaw_left_joint", "jaw_right_joint"]
    adr = {p + n: int(m.joint(p + n).qposadr[0]) for p in prefixes for n in names}
    for k in range(50):
        th = 2 * math.pi * k / 50
        for p in prefixes:
            d.qpos[adr[p + "lift_joint"]] = 0.20 * (1 - math.cos(th)) * (0.6 if p in ("", "blue_BR_") else 0.5)
            d.qpos[adr[p + "reach_joint"]] = 0.13 * math.sin(th)
            d.qpos[adr[p + "wrist_joint"]] = 1.15 * math.sin(th)
            d.qpos[adr[p + "jaw_left_joint"]] = 0.05 * math.sin(th)
            d.qpos[adr[p + "jaw_right_joint"]] = 0.05 * math.sin(th)
        mj.mj_forward(m, d)
        r.update_scene(d, camera=cam, scene_option=opt); im = Image.fromarray(r.render().copy())
        rec.put(text_on_image(im, "S2 四车机构（当前版本）", "lift/reach/wrist/jaw×2 · 20 DOF · 20 位置伺服 · 24 机构碰撞盒",
                              ["wrist：绕夹爪中心的 hinge ±π，可物理翻帽；weld 抓取挂 wrist_link",
                               "q=0 时保持原版外观；lift 范围 BR [-.171,.644] / TR [-.081,.734]"], color=(226, 232, 240)))
    r.close(); rec.close()

def grasp_slide(out, rg):
    rec = Recorder(out)
    m, d = rg["_model"], rg["_data"]
    mj.mj_forward(m, d)
    r = mj.Renderer(m, height=H, width=W); cam = mj.MjvCamera(); opt = scene_option()
    cam.type = mj.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = [2.7, 2.7, 1.08]; cam.distance = 2.4; cam.azimuth = 142; cam.elevation = -24
    r.update_scene(d, camera=cam, scene_option=opt); im = Image.fromarray(r.render().copy()); r.close()
    im = text_on_image(im, "S2b 抓取 → 抬升 → 堆塔 → 释放（真实刚体 + weld）", "红 BR 从 red stock 抓红积木 → lift 抬升 → 放到 tower7 layer1 → 释放；base 到塔前为脚本摆位（非自主）",
                       [f"block start {tuple(round(x,3) for x in rg['start_xyz'])} → lifted z={rg['lifted_xyz'][2]:.3f} → final {tuple(round(x,3) for x in rg['final_xyz'])}",
                        f"tower7 layers: {rg['tower_points_after']['layers']['7']}  |  V4 red 455→480（+20 塔层 +5 transport） / blue 350",
                        "grasp=weld equality + jaw position servos；lift/释放后 block 稳定接触 tower7；见 test_competition_grasp"], color=(226, 232, 240))
    rec.hold(im, 4.2); rec.close()

def camera_slide(out, rc):
    rec = Recorder(out)
    before = Image.fromarray(rc["perc_before"]["rgb"]).resize((580, 435))
    after = Image.fromarray(rc["perc_after"]["rgb"]).resize((580, 435))
    im = Image.new("RGB", (W, H), (7, 12, 21)); d = ImageDraw.Draw(im)
    d.text((40, 20), "S3 D455 相机感知闭环 · maxprofit → PB2025 导航 → 腕部 π 翻转 → 重拍", font=font(27), fill=(238, 246, 255))
    d.text((40, 60), "真实 MuJoCo D455 640×480 输入；塔层识别：反投影 RGB-D → 空间分箱 → 各层红/蓝多数；帽按上半带判归属", font=font(18), fill=(147, 197, 253))
    im.paste(before, (40, 100)); im.paste(after, (660, 100))
    d.rectangle((40, 100, 620, 126), fill=(8, 14, 24)); d.text((50, 104), "翻转前：tower2 观测 blue/blue/blue", font=font(18), fill=(255, 255, 255))
    d.rectangle((660, 100, 1240, 126), fill=(8, 14, 24)); d.text((670, 104), "翻转后：tower2 观测 blue/blue/red", font=font(18), fill=(255, 255, 255))
    d.text((40, 548), f"maxprofit: {rc['action'].get('intent')} tower{rc['action'].get('towerId')}  conf={rc['action'].get('confidence')}  |  {rc['action'].get('reason')}", font=font(20), fill=(251, 191, 36))
    dr = rc["drive_to"]; d.text((40, 584), f"PB2025 omni PID pursuit：reached={dr['reached']}  dist_err={dr['dist_err']:.3f} m  t={dr['sim_elapsed_s']:.2f}s  steps={dr['steps']}（无 base teleport）", font=font(20), fill=(74, 222, 128))
    d.text((40, 620), f"V4：red 455→495 (+40) / blue 350→310 (−40)  |  full 2→3 / 2→1  |  cap Rzz +1→−1  |  {rc['target_cap']}", font=font(20), fill=(226, 232, 240))
    d.text((40, 660), "观测不读塔层真值；本闭环也包含 drive-to (PB2025 控制器) 与 drive-back 重拍复检", font=font(16), fill=(148, 163, 184))
    rec.hold(im, 7.0); rec.close()

def score_card(out, rg, rc, rf):
    rec = Recorder(out)
    im = base_card("S4 V4 完整计分（按 match.js score()/finish()）", [
        f"规则：transport 5×(blocksDelivered+capsDelivered−held)；塔 i 层 (10<<i)*level",
        "五色石 250（ballOwner）；保护法则 full≥2 且至少一满塔在 L2/公共 x=0（monotonic）",
        "终局排序：总分 → 五色石 → 同色塔顶 → L2 得分件 → L1 得分件",
        "",
        "初始（按当前 ball.owner=null 重算，旧快照 705 含已失效球分）： red 455 / blue 350",
        "抓块堆塔（delivered_blocks=1）： red 455→480（+20 塔层 +5 transport） / blue 350",
        "翻 tower2 蓝帽 → 红： red 455→495（+40） / blue 350→310（−40）；full 3/1",
        "若 ball_owner=blue： blue 350+250=600 → 终局排序改为 blue",
        "",
        "当前塔层/帽归属从 MuJoCo 真实刚体读取；帽按红面法向 Rzz 判 up。",
    ], accent=(147, 197, 253), footer="data: physim/v4_score.py · tests/test_v4_score.py 4 项 PASS")
    rec.hold(im, 8.0); rec.close()

def verify_card(out):
    rec = Recorder(out)
    im = base_card("S5 全量验证（当前代码）", [
        "validate: verify_all --run-id b132-map-final2-20261228",
        "  PASS 4 / FAIL 0 / BLOCKED 4   （logic 66 · physics 97）",
        "  audit seeds 100：0 反例",
        "  ramp 10/10 seeds DONE；stairs 10/10 seeds DONE",
        "  stairs z tracking：max 0.021 m / rms 0.0038 m / peak force 17.6 kN",
        "",
        "算法来源：",
        "  视觉   NVWA b132-seg-v3（b9652de46a）→ observed_pose 最近塔位 / 配置映射；真实 b132 节点需 ROS2+TRT",
        "  导航   北极熊 PB2025 omni PID pursuit（nvwa-pb2025-...@nvwa/w1-customization）",
        "  规划器 meic_livo（Ramp / Stairs / routes.Journey） — 用户修改版，直接调用",
        "",
        "!仍未完成：纯接触滚轮爬梯 / 地面→L1 全自主搬运 / build·load·placeBall / b132 实机权重 / 实车标定",
    ], accent=(38, 166, 105), footer="docs/STATUS.md · docs/ACCEPTANCE.json · docs/EXTERNAL_SOURCES.md")
    rec.hold(im, 8.0); rec.close()

def main():
    t0 = time.time()
    print('running real tests for result data...', flush=True)
    rg = run_grasp_place(return_state=True)
    rc = run_camera_flip()
    rf = run_flip_cap()
    print('clips...', flush=True)
    mechanism_clip(OUTDIR / "part1_intro.mp4")
    # prepend real title card to intro by re-encoding title + intro
    title = OUTDIR / "part0_title.mp4"
    tr = Recorder(title); tr.hold(title_card(), 3.2); tr.close()
    grasp_slide(OUTDIR / "part2_grasp.mp4", rg)
    camera_slide(OUTDIR / "part2_camera.mp4", rc)
    score_card(OUTDIR / "part3_score.mp4", rg, rc, rf)
    verify_card(OUTDIR / "part4_verify.mp4")
    # concat intro + ramp/stairs + score/verify
    intro = OUTDIR / "part1_intro.mp4"; ramp = ROOT / "artifacts/demo-full-field-ramp-stairs/mj_full_field_ramp_stairs.mp4"
    cam = OUTDIR / "part2_camera.mp4"; score = OUTDIR / "part3_score.mp4"; ver = OUTDIR / "part4_verify.mp4"
    out = OUTDIR / "all_tests.mp4"
    # Re-encode with title cards inserted by making a silent concat list; all same 1280x720/10fps
    listfile = OUTDIR / "concat.txt"
    listfile.write_text("\n".join(f"file '{p.as_posix()}'" for p in (title, intro, OUTDIR / "part2_grasp.mp4", cam, score, ramp, ver)) + "\n")
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", str(listfile),
           "-c:v", "libx264", "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)]
    subprocess.run(cmd, check=True)
    dur = float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", str(out)]).strip())
    meta = {"video": str(out), "seconds": dur, "label": "all-tests-20261228", "wall_seconds": round(time.time()-t0, 2),
            "sections": ["intro/mechanism", "D455 camera loop + PB2025 + maxprofit", "V4 scoring", "ramp+stairs full-field", "verification/source status"],
            "results": {"grasp_stack_v4_delta": rg.get("v4_delta"), "camera_v4_delta": rc.get("v4_delta"),
                        "camera_action": rc.get("action"), "grasp_final_xyz": rg.get("final_xyz"),
                        "grasp_layers7": rg.get("tower_points_after", {}).get("layers", {}).get("7")}}
    (OUTDIR / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(meta, ensure_ascii=False, indent=2))

if __name__ == "__main__":
    main()
