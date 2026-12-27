#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""录制当前 sim_closed_loop 的坡道演示视频（seed 7）。

画面：第三人称 MuJoCo / 前视 D455 RGB / 对齐深度 / 实时 HUD。
这不是完整 3D 导航，也不是实车；当前外参为 provisional_user_authorized。
用法：
  .venv/bin/python scripts/render_sim_video.py --out artifacts/demo-.../sim_demo.mp4
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageEnhance, ImageFont

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import mujoco as mj  # noqa: E402

from physim.integrated_loop import run_integrated  # noqa: E402
from physim.d455 import render_d455  # noqa: E402

W, H = 1280, 720
HEADER = 44
MAIN_W, MAIN_H = 860, 484
RIGHT_X, RIGHT_W = 870, 400
RGB_H, DEPTH_H = 300, 300
RGB_Y, DEPTH_Y = HEADER, HEADER + 300
TELEM_Y = 528
FOOTER_Y = 648


def get_font(size):
    for p in ("/System/Library/Fonts/Hiragino Sans GB.ttc",
              "/System/Library/Fonts/STHeiti Medium.ttc",
              "/System/Library/Fonts/Supplemental/Arial Unicode.ttf",
              "/Library/Fonts/Arial Unicode.ttf"):
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, size)
            except Exception:  # noqa: BLE001
                pass
    return ImageFont.load_default()


F_TITLE = get_font(22)
F_SUB = get_font(15)
F_LABEL = get_font(16)
F_TELEM = get_font(19)
F_FOOT = get_font(15)
F_BIG = get_font(32)


def draw_bar(overlay, box, alpha=190):
    d = ImageDraw.Draw(overlay)
    d.rectangle(box, fill=(8, 12, 18, alpha))


def depth_rgb(depth_m, valid):
    """Near=warm/red, far=blue; invalid black. Depth is metres along optical axis."""
    d = np.nan_to_num(depth_m, nan=8.0)
    n = np.clip(d / 8.0, 0, 1)
    rgb = np.zeros((*d.shape, 3), dtype=np.uint8)
    rgb[..., 0] = np.clip((1 - n) * 255, 0, 255).astype(np.uint8)
    rgb[..., 1] = np.clip((1 - n) * 150, 0, 255).astype(np.uint8)
    rgb[..., 2] = np.clip(n * 255, 0, 255).astype(np.uint8)
    rgb[~valid] = 0
    return rgb


class VideoRecorder:
    def __init__(self, out_path: Path, fps: int = 10, preview_dir: Path | None = None,
                 max_frames: int | None = None, ffmpeg: str = "ffmpeg"):
        self.out = Path(out_path)
        self.out.parent.mkdir(parents=True, exist_ok=True)
        self.fps = fps
        self.preview_dir = Path(preview_dir) if preview_dir else None
        if self.preview_dir:
            self.preview_dir.mkdir(parents=True, exist_ok=True)
        self.max_frames = max_frames
        self.ext_renderer = None
        self.cam = None
        self.frames_written = 0
        self.last_t = None
        self.last_frame = None
        self.first_t = None
        self.proc = None
        self.ffmpeg = ffmpeg
        self.phase_first = {}

    def _open(self):
        cmd = [self.ffmpeg, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
               "-s", f"{W}x{H}", "-r", str(self.fps), "-i", "-", "-an", "-c:v", "libx264",
               "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
               str(self.out)]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)

    def write_frame(self, img: Image.Image):
        if self.max_frames is not None and self.frames_written >= self.max_frames:
            return
        if self.proc is None:
            self._open()
        self.last_frame = img.copy()
        self.proc.stdin.write(img.convert("RGB").tobytes())
        self.frames_written += 1
        if self.preview_dir and self.frames_written in (1, 2, 40, 80, 120, 160, 200):
            img.save(self.preview_dir / f"frame_{self.frames_written:04d}.png")

    def __call__(self, info):
        if self.max_frames is not None and self.frames_written >= self.max_frames:
            return
        model, data = info["model"], info["data"]
        if self.ext_renderer is None:
            self.ext_renderer = mj.Renderer(model, height=MAIN_H, width=MAIN_W)
            self.cam = mj.MjvCamera()
            self.cam.type = mj.mjtCamera.mjCAMERA_FREE
        # third-person follow camera; look slightly above the base center
        x, y, z = info["x"], info["est"][1] if len(info["est"]) > 1 else 0.0, info["z"]
        self.cam.lookat[:] = [x + 0.15, 0.0, z + 0.16]
        self.cam.distance = 3.6
        self.cam.azimuth = 62.0
        self.cam.elevation = -20.0
        self.ext_renderer.update_scene(data, camera=self.cam)
        ext = Image.fromarray(self.ext_renderer.render().copy())
        # slightly brighten only for readability (not a sensor output)
        ext = ImageEnhance.Brightness(ext).enhance(1.25)
        d455 = render_d455(model, data, width=640, height=480)
        rgb = Image.fromarray(d455["rgb"]).resize((RIGHT_W, RGB_H))
        rgb = ImageEnhance.Brightness(rgb).enhance(1.25)
        dep = Image.fromarray(depth_rgb(d455["depth_m"], d455["valid"])).resize((RIGHT_W, DEPTH_H))

        canvas = Image.new("RGB", (W, H), (8, 12, 18))
        canvas.paste(ext, (0, HEADER))
        canvas.paste(rgb, (RIGHT_X, RGB_Y))
        canvas.paste(dep, (RIGHT_X, DEPTH_Y))
        overlay = Image.new("RGBA", (W, H), (0, 0, 0, 0))
        ow = ImageDraw.Draw(overlay)

        # header
        ow.rectangle((0, 0, W, HEADER), fill=(10, 20, 32, 245))
        ow.text((10, 8), "meic_sim · 四舵轮 BR 坡道闭环 (sim_closed_loop)", font=F_TITLE, fill=(238, 246, 255, 255))
        ow.text((W - 420, 14), "seed 7 · field=web_v4 · ramp.nuwa_v4.yaml", font=F_SUB, fill=(147, 197, 253, 255))
        # right panel labels
        ow.rectangle((RIGHT_X, RGB_Y, RIGHT_X + RIGHT_W, RGB_Y + 28), fill=(0, 0, 0, 150))
        ow.text((RIGHT_X + 8, RGB_Y + 5), "D455 RGB · 前视 · 640×480 (sim 30Hz 配置)", font=F_SUB, fill=(235, 235, 235, 255))
        ow.rectangle((RIGHT_X, DEPTH_Y, RIGHT_X + RIGHT_W, DEPTH_Y + 28), fill=(0, 0, 0, 150))
        ow.text((RIGHT_X + 8, DEPTH_Y + 5), "D455 aligned depth (m)  near→红 / far→蓝 / 黑=无效",
                font=F_SUB, fill=(235, 235, 235, 255))
        # telemetry panel (left below main view)
        ow.rectangle((0, TELEM_Y, MAIN_W, FOOTER_Y), fill=(10, 16, 24, 235))
        t = info["sim_t"] - 1.0
        err = math.dist(info["est"], [info["x"], info["est"][1], info["z"]])
        state_name = {0: "IDLE", 1: "RUNNING", 2: "SUCCEEDED", 3: "FAILED"}.get(info["mcu_status"], "?")
        ev = info.get("evidence") or {}
        ok = lambda k: "OK" if ev.get(k) else "--"
        lines = [
            f"t = {t:6.2f} s    phase = {info['phase']:<6}    x = {info['x']:6.3f} m    z = {info['z']:5.3f} m    speed = {info['speed']:.3f} m/s",
            f"MCU status = {state_name:<9} ack = {info['mcu_ack']:>4}    ready = {str(info['ready']):<5}    link task/running = {info['link_task']}/{info['link_running']}    est.error = {err*1000:.1f} mm",
            f"evidence  landed {ok('landed')}   past_edge {ok('past_edge')}   settled {ok('settled')}    |  outcome = {info.get('outcome', '')}",
        ]
        for i, line in enumerate(lines):
            ow.text((14, TELEM_Y + 8 + i * 26), line, font=F_TELEM, fill=(220, 236, 255, 255))

        # footer
        ow.rectangle((0, FOOTER_Y, W, H), fill=(12, 20, 32, 255))
        ow.text((10, FOOTER_Y + 8),
                "No real robot · D455/MID360/IMU extrinsics = provisional · 本视频只演示坡道段，未含完整 3D 导航/全场比赛",
                font=F_SUB, fill=(203, 213, 225, 255))
        ow.text((10, FOOTER_Y + 31),
                f"frames {self.frames_written:03d} @ {self.fps} fps · MuJoCo contact · MEIC v2 bytes · VirtualMCU handshake · ProprioceptiveOdometry",
                font=F_FOOT, fill=(148, 163, 184, 255))

        canvas = Image.alpha_composite(canvas.convert("RGBA"), overlay).convert("RGB")
        self.write_frame(canvas)
        self.last_t = t
        self.frames_written += 0

    def title_card(self, lines):
        img = Image.new("RGB", (W, H), (8, 14, 24))
        d = ImageDraw.Draw(img)
        y = 190
        for text, font, color in lines:
            d.text((70, y), text, font=font, fill=color)
            y += 66
        for _ in range(int(self.fps * 1.8)):
            self.write_frame(img)

    def finish(self, summary):
        # hold final frame 1.5 s; then a text end card 2 s
        if self.last_frame is not None:
            for _ in range(int(self.fps * 1.0)):
                self.write_frame(self.last_frame)
            end = Image.new("RGB", (W, H), (8, 14, 24))
            d = ImageDraw.Draw(end)
            lines = [
                ("DONE", F_BIG, (74, 222, 128)),
                (f"x = {summary.get('x', 0):.4f} m    base_z = {summary.get('base_z', 0):.4f} m", F_TELEM, (226, 232, 240)),
                (f"estimate error = {summary.get('estimate_error_m', 0)*1000:.1f} mm", F_TELEM, (226, 232, 240)),
                ("坡道段闭环完成；下一步：OctoMap + 语义三维地图 + 三维可通行性", F_TELEM, (147, 197, 253)),
            ]
            yy = 220
            for text, font, color in lines:
                d.text((70, yy), text, font=font, fill=color)
                yy += 62
            for _ in range(int(self.fps * 2.0)):
                self.write_frame(end)
        if self.proc is not None:
            self.proc.stdin.close()
            rc = self.proc.wait()
            if rc != 0:
                raise RuntimeError(f"ffmpeg failed rc={rc}")


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "artifacts" / "demo-sim-closed-loop" / "sim_ramp_seed7.mp4"))
    ap.add_argument("--preview-dir", default=None)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--fps", type=int, default=10)
    ap.add_argument("--max-frames", type=int, default=None)
    ap.add_argument("--ffmpeg", default="ffmpeg")
    args = ap.parse_args(argv)
    out = Path(args.out)
    rec = VideoRecorder(out, args.fps, Path(args.preview_dir) if args.preview_dir else None,
                        args.max_frames, args.ffmpeg)
    rec.title_card([
        ("meic_sim · 目前仿真效果", get_font(42), (238, 246, 255)),
        ("四舵轮 BR · 坡道闭环 · seed 7 · MuJoCo + MEIC v2 + VirtualMCU", get_font(27), (147, 197, 253)),
        ("车型：Nuwa-R1-V4.zip 的 vehicle.js 参数化四舵轮 URDF", F_TELEM, (203, 213, 225)),
        ("传感器：MID360 射线 + 轮编码器 + IMU + 临时 D455 外参 RGB-D", F_TELEM, (203, 213, 225)),
        ("注意：这是坡道段，不是完整 3D 导航或实车验证", F_TELEM, (251, 191, 36)),
    ])
    t0 = time.time()
    result = run_integrated(seed=args.seed, trace=[], record_callback=rec,
                            record_every=max(1, round(400 / args.fps)))
    rec.finish(result)
    summary = {k: result[k] for k in ("outcome", "reason", "x", "base_z", "estimate_error_m",
                                      "max_s", "trace_len", "pose_source")}
    info = {"video": str(out), "seed": args.seed, "fps": args.fps,
            "frames": rec.frames_written, "seconds": round(time.time() - t0, 2),
            "summary": summary,
            "note": "sim_closed_loop ramp segment only; D455/MID360/IMU extrinsics provisional"}
    meta = out.with_suffix(".json")
    meta.write_text(json.dumps(info, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(info, ensure_ascii=False, indent=2))
    return 0 if result["outcome"] == "DONE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
