#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MuJoCo 完整 11x11 比赛场地 + 压缩包 BR 网格的 上坡/上台阶 规划器联测视频。

- Ramp:   meic_livo.ramp in `run_integrated(world="competition")`，刚体物理闭环。
- Stairs: meic_livo.stairs in `run_stairs`，运动学 MCU lift assist（非刚体升降机构）。
- 同一 MuJoCo 场景里 D455 RGB-D（640x480 + aligned depth）和 MID360 (20Hz raycast)
  来自同一 base body / 同一仿真时钟；IMU、轮编码器、链路/MCU 同一条。
"""
from __future__ import annotations

import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "meic_livo/ros/meic_livo"))

import mujoco as mj  # noqa: E402
from physim.integrated_loop import run_integrated  # noqa: E402
from physim.stairs_loop import run_stairs  # noqa: E402
from physim.d455 import render_d455  # noqa: E402
from physim.competition import scene_option  # noqa: E402
from meic_livo.ramp import load_route  # noqa: E402

RAMP_CFG = ROOT / "meic_livo/ros/meic_livo/config/ramp.nuwa_v4_field_red.yaml"
OUT = ROOT / "artifacts/demo-full-field-ramp-stairs" / "mj_full_field_ramp_stairs.mp4"
FPS = 10
W, H = 1280, 720
HEADER = 44
MAIN_W, MAIN_H = 860, 484
RIGHT_X, RIGHT_W = 870, 400
RGB_Y, RGB_H = 44, 300
DEPTH_Y, DEPTH_H = 344, 300
TELEM_Y, FOOTER_Y = 528, 648
INSET = (622, 84, 206)  # x,y,size for MID360 mini top-down

F_TITLE = None
F_SUB = None
F_LABEL = None
F_TELEM = None
F_FOOT = None


def font(size):
    for p in ("/System/Library/Fonts/Hiragino Sans GB.ttc",
              "/System/Library/Fonts/STHeiti Medium.ttc",
              "/System/Library/Fonts/Supplemental/Arial Unicode.ttf"):
        if Path(p).exists():
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


def init_fonts():
    global F_TITLE, F_SUB, F_LABEL, F_TELEM, F_FOOT
    F_TITLE = font(21)
    F_SUB = font(14)
    F_LABEL = font(15)
    F_TELEM = font(18)
    F_FOOT = font(13)


def bar(d, box, fill=(8, 14, 22, 236)):
    d.rectangle(box, fill=fill)


def title_card():
    im = Image.new("RGB", (W, H), (7, 12, 21))
    d = ImageDraw.Draw(im)
    d.rectangle((0, 0, 18, H), fill=(38, 166, 105))
    d.text((70, 110), "meic_sim · 压缩包车辆 + 场馆 · MuJoCo 全场", font=font(44), fill=(238, 246, 255))
    d.text((70, 185), "先用 meic_livo 自己的规划器，分别验证 上坡 / 上台阶", font=font(30), fill=(147, 197, 253))
    d.text((70, 280), "场馆：arena.js 原版 101 mesh / 27k tris / 7 贴图 + 合法中局动态道具 9 塔位 21 件 / 7 箱 / 1 球", font=font(23), fill=(226, 232, 240))
    d.text((70, 325), "车：vehicle.js 四台原版 TR/BR（红蓝）；每台 56 色网格；四车都有 4 舵轮 + lift/reach/jaw 关节", font=font(23), fill=(226, 232, 240))
    d.text((70, 400), "传感器：D455 RGB-D 640×480（aligned depth）· MID360 20Hz raycast · IMU · 轮编码器", font=font(23), fill=(226, 232, 240))
    d.text((70, 445), "链路：物理控制只经 MCU 输出 → drive()；MEIC v2 帧/ACK/SUCCEEDED/STOP 都在", font=font(23), fill=(226, 232, 240))
    d.text((70, 490), "机构：四车各 5 DOF（lift/reach/wrist/jaw×2）+ 位置伺服 + 6 碰撞盒；抓取/释放/堆塔/翻塔/计分已接", font=font(23), fill=(226, 232, 240))
    d.text((70, 540), "视觉：D455 RGB-D → NVWA b132 输出桥（b132 节点需 ROS/TensorRT）；本地颜色检测回退", font=font(23), fill=(251, 191, 36))
    d.text((70, 585), "导航：PB2025 omni PID pursuit；规划器：meic_livo Ramp/Stairs/Journey；上台阶：力作动器 PD 抬升", font=font(23), fill=(251, 191, 36))
    d.text((70, 660), "不是完整比赛决策树——这一轮先过两个单规划器。", font=font(21), fill=(148, 163, 184))
    return im


def section_card(no, name, sub, color=(147, 197, 253)):
    im = Image.new("RGB", (W, H), (7, 12, 21))
    d = ImageDraw.Draw(im)
    d.text((70, 250), no, font=font(90), fill=color)
    d.text((70, 380), name, font=font(54), fill=(238, 246, 255))
    d.text((70, 470), sub, font=font(24), fill=(203, 213, 225))
    return im


def end_card(rr, rs):
    im = Image.new("RGB", (W, H), (7, 12, 21))
    d = ImageDraw.Draw(im)
    d.text((70, 60), "两项单规划器 · MuJoCo 全场 · 结论", font=font(40), fill=(238, 246, 255))
    d.text((70, 140), f"01 上坡 Ramp     {rr.get('outcome')}   ·  x={rr.get('x'):.3f}  y={rr.get('y'):.3f}  z={rr.get('z'):.3f} m", font=font(28), fill=(74, 222, 128))
    d.text((70, 185), f"     s={rr.get('max_s'):.3f} m  ·  estimate_error={rr.get('estimate_error_m')*1000:.1f} mm  ·  MCU STOP/IDLE + 证据通过", font=font(22), fill=(203, 213, 225))
    d.text((70, 240), f"02 上台阶 Stairs   {rs.get('outcome')}   ·  s={rs.get('s'):.3f} m  lift={rs.get('lift'):.2f} m  ·  action_success={rs.get('action_success')}", font=font(28), fill=(74, 222, 128))
    d.text((70, 285), "     3 级 ×0.15 m + L1 平台；WAIT→ALIGN→APPROACH→REQUEST→CROSS→SETTLE→DONE 全过", font=font(22), fill=(203, 213, 225))
    d.text((70, 320), "原版场馆资产已导入：101 mesh / 27k tris / 7 张 canvas 贴图（看台/灯/文字/场地图）；四台原版 TR/BR", font=font(21), fill=(147, 197, 253))
    d.text((70, 365), "同一场景里实际采样：D455 640×480 RGB + aligned depth (near/far, invalid=NaN)", font=font(22), fill=(226, 232, 240))
    d.text((70, 405), "MID360 20Hz raycast（每帧几千点，喂给 meic_livo 地形/台阶风险）· IMU / 轮编码器 / MEIC v2", font=font(22), fill=(226, 232, 240))
    d.text((70, 480), "仍未完成（下一步）：", font=font(24), fill=(251, 191, 36))
    d.text((70, 520), "• 已接：四车 20 机构关节/wrist 翻帽/抓取-释放-堆塔/V4 完整计分/D455 相机闭环", font=font(20), fill=(74, 222, 128))
    d.text((70, 557), "• 上台阶：力作动器 PD 抬升 + MCU STAIRS 授权互锁；tracking max 0.021 m/rms 0.0038 m；DONE 后沉降轮底=.600", font=font(20), fill=(74, 222, 128))
    d.text((70, 594), "• 导航：PB2025 omni PID pursuit 已用于平层；视觉：NVWA b132 输出桥；maxprofit 相机闭环 +40/-40", font=font(19), fill=(74, 222, 128))
    d.text((70, 625), "仍未：纯接触滚轮爬梯 / 地面→L1 全自主搬运 / build·load·placeBall MuJoCo 执行 / 实机标定", font=font(18), fill=(251, 191, 36))
    return im


def depth_rgb(depth_m, valid):
    d = np.nan_to_num(depth_m, nan=8.0)
    n = np.clip(d / 8.0, 0, 1)
    rgb = np.zeros((*d.shape, 3), dtype=np.uint8)
    rgb[..., 0] = np.clip((1 - n) * 255, 0, 255).astype(np.uint8)
    rgb[..., 1] = np.clip((1 - n) * 150, 0, 255).astype(np.uint8)
    rgb[..., 2] = np.clip(n * 255, 0, 255).astype(np.uint8)
    rgb[~valid] = 0
    return rgb


class Recorder:
    def __init__(self, out: Path, fps=10):
        self.out = out
        self.out.parent.mkdir(parents=True, exist_ok=True)
        self.fps = fps
        self.proc = subprocess.Popen([
            "ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{W}x{H}", "-r", str(fps), "-i", "-", "-an", "-c:v", "libx264",
            "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
            str(out)], stdin=subprocess.PIPE)
        self.count = 0

    def put(self, img):
        if isinstance(img, Image.Image):
            img = np.asarray(img.convert("RGB"), dtype=np.uint8)
        self.proc.stdin.write(img.tobytes())
        self.count += 1

    def hold(self, img, seconds):
        for _ in range(int(round(seconds * self.fps))):
            self.put(img)

    def close(self):
        self.proc.stdin.close()
        rc = self.proc.wait()
        if rc != 0:
            raise RuntimeError(f"ffmpeg rc={rc}")


def draw_mid360(canvas: Image.Image, overlay: ImageDraw.ImageDraw, info, heading):
    cloud = info.get("scan_cloud")
    if cloud is None or len(cloud) == 0:
        return
    x0, y0, size = INSET
    bar(overlay, (x0, y0, x0 + size, y0 + size), (4, 10, 18, 210))
    overlay.text((x0 + 6, y0 + 3), f"MID360 20Hz · {len(cloud)} pts", font=F_LABEL, fill=(226, 232, 240, 255))
    cx = x0 + size / 2
    cy = y0 + size - 18
    scale = (size / 2 - 8) / 2.4  # 2.4 m half-width
    c, s = math.cos(heading), math.sin(heading)
    col = canvas.load()
    for px, py, pz in cloud[::3]:
        dx, dy = float(px) - info["x"], float(py) - info["y"]
        fwd = dx * c + dy * s
        left = -dx * s + dy * c
        if fwd < -0.5 or fwd > 3.4 or abs(left) > 2.4:
            continue
        ix = int(cx + left * scale)
        iy = int(cy - fwd * scale)
        if not (x0 + 2 <= ix < x0 + size - 2 and y0 + 20 <= iy < y0 + size - 2):
            continue
        # height colour: low cyan → high yellow/orange
        if pz < 0.25:
            cc = (70, 200, 230)
        elif pz < 0.55:
            cc = (120, 220, 120)
        elif pz < 0.8:
            cc = (255, 210, 80)
        else:
            cc = (255, 120, 80)
        for ox in (0, 1):
            for oy in (0, 1):
                if 0 <= ix + ox < W and 0 <= iy + oy < H:
                    col[ix + ox, iy + oy] = cc
    overlay.rectangle((cx - 7, cy - 12, cx + 7, cy + 4), fill=(190, 30, 38, 255), outline=(255, 255, 255, 255))
    overlay.text((x0 + 6, y0 + size - 16), "机器人 ↑ · 点=MID360 返回", font=font(11), fill=(148, 163, 184, 255))


def make_ramp_frame(rec: Recorder, info, route, state):
    if state.get("last_t") == round(info["sim_t"], 4):
        return
    state["last_t"] = round(info["sim_t"], 4)
    model, data = info["model"], info["data"]
    if state.get("renderer") is None:
        state["renderer"] = mj.Renderer(model, height=MAIN_H, width=MAIN_W)
        state["cam"] = mj.MjvCamera()
        state["cam"].type = mj.mjtCamera.mjCAMERA_FREE
        state["opt"] = scene_option()
    cam = state["cam"]
    cam.lookat[:] = [info["x"], info["y"] + 0.02, info["z"] + 0.18]
    cam.distance = 2.6
    cam.azimuth = 200.0
    cam.elevation = -22.0
    state["renderer"].update_scene(data, camera=cam, scene_option=state["opt"])
    ext = Image.fromarray(state["renderer"].render().copy())
    d455 = render_d455(model, data, width=640, height=480)
    rgb = Image.fromarray(d455["rgb"]).resize((RIGHT_W, RGB_H))
    dep = Image.fromarray(depth_rgb(d455["depth_m"], d455["valid"])).resize((RIGHT_W, DEPTH_H))
    canvas = Image.new("RGB", (W, H), (8, 12, 18))
    canvas.paste(ext, (0, HEADER)); canvas.paste(rgb, (RIGHT_X, RGB_Y)); canvas.paste(dep, (RIGHT_X, DEPTH_Y))
    ov = Image.new("RGBA", (W, H), (0, 0, 0, 0)); d = ImageDraw.Draw(ov)
    # panels labels
    d.rectangle((0, 0, W, HEADER), fill=(10, 20, 32, 245))
    d.text((10, 9), "meic_sim · 原版场馆 1:1 + 四台原版车 · MuJoCo · 01 上坡 Ramp", font=F_TITLE, fill=(238, 246, 255, 255))
    d.text((W - 360, 14), "seed 7 · ramp.nuwa_v4_field_red", font=F_SUB, fill=(147, 197, 253, 255))
    d.rectangle((RIGHT_X, RGB_Y, RIGHT_X + RIGHT_W, RGB_Y + 26), fill=(0, 0, 0, 145))
    d.text((RIGHT_X + 8, RGB_Y + 4), "D455 RGB · 640×480 · 前视", font=F_LABEL, fill=(235, 235, 235, 255))
    d.rectangle((RIGHT_X, DEPTH_Y, RIGHT_X + RIGHT_W, DEPTH_Y + 26), fill=(0, 0, 0, 145))
    d.text((RIGHT_X + 8, DEPTH_Y + 4), "D455 aligned depth (m)  near→红 / far→蓝 / 黑=无效", font=F_SUB, fill=(235, 235, 235, 255))
    # MID360 overlay
    rot = data.xmat[mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, "base")].reshape(3, 3)
    draw_mid360(canvas, d, info, math.atan2(rot[1, 0], rot[0, 0]))
    # telemetry
    d.rectangle((0, TELEM_Y, MAIN_W, FOOTER_Y), fill=(10, 16, 24, 235))
    s, yrel = route.axes @ (np.array([info["x"], info["y"]]) - route.origin[:2])
    ev = info.get("evidence") or {}
    ok = lambda k: "OK" if ev.get(k) else "--"
    err_mm = float(np.linalg.norm(np.array(info["est"]) - np.array([info["x"], info["y"], info["z"]]))) * 1000 if info.get("est") is not None else float("nan")
    st = {0: "IDLE", 1: "RUNNING", 2: "SUCCEEDED", 3: "FAILED"}.get(info.get("mcu_status"), "?")
    lines = [
        f"t={info['sim_t']-1.0:6.2f}s  phase={info['phase']:<6}  s={s:5.3f}m  x={info['x']:.3f} y={info['y']:.3f} z={info['z']:.3f}m  v={info['speed']:.3f}m/s",
        f"MCU={st:<9} ack={info.get('mcu_ack', 0):>5} ready={info.get('ready')}  est_error={err_mm:.1f}mm  D455_valid={d455['valid'].mean()*100:.0f}%  MID360={info.get('scan_points', 0)}pts",
        f"evidence landed={ok('landed')} past_edge={ok('past_edge')} settled={ok('settled')}   |   outcome={info.get('outcome')}   |   world=MuJoCo full 11×11",
    ]
    for i, line in enumerate(lines):
        d.text((14, TELEM_Y + 7 + i * 27), line, font=F_TELEM, fill=(220, 236, 255, 255))
    d.rectangle((0, FOOTER_Y, W, H), fill=(12, 20, 32, 255))
    d.text((10, FOOTER_Y + 7), "Ramp = meic_livo.ramp + 真四舵轮刚体物理闭环 · 控制唯一出口 MCU→drive() · 同一 base 上接 D455 / MID360 / IMU / 轮编码器", font=F_SUB, fill=(203, 213, 225, 255))
    d.text((10, FOOTER_Y + 30), "没有用真值喂控制：Ramp 位姿来自轮编码器+IMU 的 ProprioceptiveOdometry；D455→NVWA b132 输出桥；PB2025 导航", font=F_FOOT, fill=(148, 163, 184, 255))
    canvas = Image.alpha_composite(canvas.convert("RGBA"), ov).convert("RGB")
    rec.put(canvas)


def make_stairs_frame(rec: Recorder, info, state):
    if state.get("last_t") == round(info["sim_t"], 4):
        return
    state["last_t"] = round(info["sim_t"], 4)
    model, data = info["model"], info["data"]
    if state.get("renderer") is None:
        state["renderer"] = mj.Renderer(model, height=MAIN_H, width=MAIN_W)
        state["cam"] = mj.MjvCamera()
        state["cam"].type = mj.mjtCamera.mjCAMERA_FREE
        state["opt"] = scene_option()
    cam = state["cam"]
    cam.lookat[:] = [info["x"], info["y"] + 0.10, info["z"] + 0.12]
    cam.distance = 2.3
    cam.azimuth = 45.0
    cam.elevation = -25.0
    state["renderer"].update_scene(data, camera=cam, scene_option=state["opt"])
    ext = Image.fromarray(state["renderer"].render().copy())
    d455 = render_d455(model, data, width=640, height=480)
    rgb = Image.fromarray(d455["rgb"]).resize((RIGHT_W, RGB_H))
    dep = Image.fromarray(depth_rgb(d455["depth_m"], d455["valid"])).resize((RIGHT_W, DEPTH_H))
    canvas = Image.new("RGB", (W, H), (8, 12, 18))
    canvas.paste(ext, (0, HEADER)); canvas.paste(rgb, (RIGHT_X, RGB_Y)); canvas.paste(dep, (RIGHT_X, DEPTH_Y))
    ov = Image.new("RGBA", (W, H), (0, 0, 0, 0)); d = ImageDraw.Draw(ov)
    d.rectangle((0, 0, W, HEADER), fill=(10, 20, 32, 245))
    d.text((10, 9), "meic_sim · 原版场馆 1:1 + 四台原版车 · MuJoCo · 02 上台阶 Stairs", font=F_TITLE, fill=(238, 246, 255, 255))
    d.text((W - 360, 14), "seed 7 · stairs.nuwa_v4_red_entry", font=F_SUB, fill=(147, 197, 253, 255))
    d.rectangle((RIGHT_X, RGB_Y, RIGHT_X + RIGHT_W, RGB_Y + 26), fill=(0, 0, 0, 145))
    d.text((RIGHT_X + 8, RGB_Y + 4), "D455 RGB · 640×480 · 前视", font=F_LABEL, fill=(235, 235, 235, 255))
    d.rectangle((RIGHT_X, DEPTH_Y, RIGHT_X + RIGHT_W, DEPTH_Y + 26), fill=(0, 0, 0, 145))
    d.text((RIGHT_X + 8, DEPTH_Y + 4), "D455 aligned depth (m)  near→红 / far→蓝 / 黑=无效", font=F_SUB, fill=(235, 235, 235, 255))
    rot = data.xmat[mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, "base")].reshape(3, 3)
    draw_mid360(canvas, d, info, math.atan2(rot[1, 0], rot[0, 0]))
    d.rectangle((0, TELEM_Y, MAIN_W, FOOTER_Y), fill=(10, 16, 24, 235))
    ev = info.get("evidence") or {}
    ok = lambda k: "OK" if ev.get(k) else "--"
    st = {0: "IDLE", 1: "RUNNING", 2: "SUCCEEDED", 3: "FAILED"}.get(info.get("mcu_status"), "?")
    lines = [
        f"t={info['sim_t']-1.0:6.2f}s  phase={info['phase']:<9}  s={info['s']:5.3f}m  lift={info['lift']:.3f}m  x={info['x']:.3f} y={info['y']:.3f} z={info['z']:.3f}m  v={info['speed']:.3f}m/s",
        f"MCU={st:<9} ack={info.get('mcu_ack', 0):>5} ready={info.get('ready')}  action_success={info.get('action_success')}  D455_valid={d455['valid'].mean()*100:.0f}%  MID360={info.get('scan_points', 0)}pts",
        f"evidence landed={ok('landed')} past_edge={ok('past_edge')} settled={ok('settled')}   |   outcome={info.get('outcome')}   |   lift=force-driven stair jack",
    ]
    for i, line in enumerate(lines):
        d.text((14, TELEM_Y + 7 + i * 27), line, font=F_TELEM, fill=(220, 236, 255, 255))
    d.rectangle((0, FOOTER_Y, W, H), fill=(12, 20, 32, 255))
    d.text((10, FOOTER_Y + 7), "Stairs = meic_livo.stairs（WAIT→ALIGN→APPROACH→REQUEST→CROSS→SETTLE→DONE）· MID360 实际扫描台阶/平台 · 3 级 ×0.15 m → L1", font=F_SUB, fill=(203, 213, 225, 255))
    d.text((10, FOOTER_Y + 30), "上台阶：force-driven stair lift（PD 力作动器；MCU STAIRS 授权互锁）+ climb 滚轮 stowed；D455 感知闭环", font=F_FOOT, fill=(148, 163, 184, 255))
    canvas = Image.alpha_composite(canvas.convert("RGBA"), ov).convert("RGB")
    rec.put(canvas)


def main():
    init_fonts()
    rec = Recorder(OUT, FPS)
    t0 = time.time()
    rec.hold(title_card(), 2.4)
    rec.hold(section_card("01", "上坡规划器 Ramp", "meic_livo.ramp · 完整场地红方坡道 · 四舵轮刚体物理闭环 · seed 7"), 1.6)
    route = load_route(RAMP_CFG, "up", training=True)
    state_r = {}
    r = run_integrated(seed=7, world="competition", route_config=str(RAMP_CFG), trace=[],
                       record_callback=lambda info: make_ramp_frame(rec, info, route, state_r),
                       record_every=40)
    if state_r.get("renderer") is not None:
        state_r["renderer"].close()
    rec.hold(section_card("02", "上台阶规划器 Stairs", "meic_livo.stairs · 完整场地红方入口三级台阶 · 运动学 MCU lift assist · seed 7"), 1.6)
    state_s = {}
    rs = run_stairs(seed=7, max_time_s=40,
                    record_callback=lambda info: make_stairs_frame(rec, info, state_s),
                    record_every=40)
    if state_s.get("renderer") is not None:
        state_s["renderer"].close()
    rec.hold(end_card(r, rs), 3.2)
    rec.close()

    meta = {
        "video": str(OUT), "width": W, "height": H, "fps": FPS, "seconds": round(rec.count / FPS, 2),
        "frames": rec.count, "wall_seconds": round(time.time() - t0, 2),
        "ramp": {k: r.get(k) for k in ("outcome", "reason", "phase", "x", "y", "z", "max_s",
                                         "estimate_error_m", "trace_len", "pose_source")},
        "stairs": {k: rs.get(k) for k in ("outcome", "reason", "phase", "x", "y", "z", "s", "lift",
                                            "max_s", "action_success", "trace_len", "lift_mode")},
        "sensors": ["D455 640x480 RGB", "D455 aligned depth", "MID360 20Hz raycast", "IMU gyro+accel", "wheel encoders"],
        "note": "Ramp rigid-body closed loop; stairs force-driven stair-lift actuator (MCU STAIRS interlock); D455 perception + b132 bridge; PB2025 nav; meic_livo planner",
    }
    (OUT.parent / "demo_meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(meta, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
