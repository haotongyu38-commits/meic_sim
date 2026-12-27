#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 record_web_match.mjs 截到的比赛场景帧合成一个带标题/URDF 展示/结果的视频。"""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "artifacts/demo-match-20261228"
FRAMES = BASE / "frames"
OUT = BASE / "nuwa_v4_match_scene.mp4"
FPS = 10
W, H = 1440, 900


def font(size):
    for p in ("/System/Library/Fonts/Hiragino Sans GB.ttc",
              "/System/Library/Fonts/STHeiti Medium.ttc",
              "/System/Library/Fonts/Supplemental/Arial Unicode.ttf"):
        if Path(p).exists():
            try: return ImageFont.truetype(p, size)
            except Exception: pass
    return ImageFont.load_default()


def title_card():
    img = Image.new("RGB", (W, H), (8, 14, 24))
    d = ImageDraw.Draw(img)
    d.rectangle((0, 0, 16, H), fill=(32, 180, 120))
    d.text((70, 170), "女娲补天 · 比赛场景仿真", font=font(58), fill=(238, 246, 255))
    d.text((70, 270), "Nuwa-R1-V4.zip 同源完整场景", font=font(36), fill=(147, 197, 253))
    d.text((70, 350), "11m × 11m 场地 · L1/L2 平台 · 入口三级阶梯 · 10 个塔位 · 红蓝 TR/BR", font=font(28), fill=(226, 232, 240))
    d.text((70, 405), "使用压缩包原始 vehicle.js 的细节车模，不是简化盒车或坡道测试场", font=font(28), fill=(226, 232, 240))
    d.text((70, 520), "注意：这是压缩包原版网页比赛场景（逻辑仿真），4× 快速推演；", font=font(26), fill=(251, 191, 36))
    d.text((70, 560), "不是 MuJoCo 物理闭环，也不是实车验证。", font=font(26), fill=(251, 191, 36))
    d.text((70, 760), "同目录下方还有新版 URDF 网格展示（与压缩包同一个车模）", font=font(24), fill=(148, 163, 184))
    return img


def urdf_card(preview_path: Path):
    img = Image.new("RGB", (W, H), (8, 14, 24))
    try:
        pic = Image.open(preview_path).convert("RGB")
        pic.thumbnail((880, 620))
        img.paste(pic, (30, 90))
        d = ImageDraw.Draw(img)
        d.text((930, 90), "新版 BR URDF 视觉", font=font(40), fill=(238, 246, 255))
        lines = ["由压缩包 vehicle.js 导出", "真实分件网格（56 个颜色分块）",
                 "轮组/上装/升降/夹爪同源", "—", "4 转向 + 4 轮", "升降 + 伸缩 + 双夹爪 + TCP",
                 "16 个关节（含3 sensor + TCP）", "质量/惯量仍是估算值",
                 "不是实车认证 CAD"]
        y = 170
        for i, line in enumerate(lines):
            d.text((930, y), line, font=font(27 if i < 4 else 23), fill=(203, 213, 225))
            y += 45
        d.text((40, 760), "URDF: robots/br_nuwa_v4.urdf · meshes: models/nuwa_r1_v4/meshes/", font=font(21), fill=(148, 163, 184))
    except Exception as exc:
        ImageDraw.Draw(img).text((60, 100), f"URDF preview missing: {exc}", fill=(255, 80, 80))
    return img


def end_card(meta):
    img = Image.new("RGB", (W, H), (8, 14, 24))
    d = ImageDraw.Draw(img)
    final = meta.get("final") or {}
    d.text((70, 170), "完整网页比赛场景 · 已结束", font=font(48), fill=(238, 246, 255))
    d.text((70, 280), f"红队 {final.get('red', '?')}  :  蓝队 {final.get('blue', '?')}", font=font(72), fill=(251, 191, 36))
    d.text((70, 395), f"4× 快速推演 · 录制 {meta.get('frames')} 帧 · 比赛时间 {final.get('time', '')} · {final.get('phase', '')}", font=font(28), fill=(203, 213, 225))
    d.text((70, 480), "来源：Nuwa-R1-V4.zip 同名完整页面（Nuwa-R1.html）", font=font(28), fill=(203, 213, 225))
    d.text((70, 530), "这一视频展示的是原版网页的场景、完整车模、塔位和比赛规则；", font=font(27), fill=(203, 213, 225))
    d.text((70, 570), "它不是 MuJoCo 物理闭环，也不是实车测试结论。", font=font(27), fill=(251, 191, 36))
    return img


def add_caption(img: Image.Image) -> Image.Image:
    """Small footer; data untouched, just labels the source."""
    over = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(over)
    d.rectangle((0, H - 36, W, H), fill=(5, 10, 16, 190))
    d.text((10, H - 31), "Nuwa-R1-V4 原版网页比赛场景（逻辑仿真，4× 推演） · 完整 11×11 场地 / 10 塔位 / 真实细节车模 · 非 MuJoCo 物理闭环 / 非实车",
           font=font(17), fill=(226, 232, 240, 255))
    return Image.alpha_composite(img.convert("RGBA"), over).convert("RGB")


def main():
    meta = json.loads((FRAMES / "meta.json").read_text())
    proc = subprocess.Popen([
        "ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
        "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
        "-preset", "fast", "-crf", "21", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
        str(OUT)], stdin=subprocess.PIPE)
    n = 0
    def put(img):
        nonlocal n
        proc.stdin.write(img.convert("RGB").tobytes()); n += 1
    t = title_card()
    for _ in range(FPS * 2): put(t)
    u = urdf_card(BASE / "urdf_br_mesh_preview.png")
    for _ in range(FPS * 3): put(u)
    frame_files = sorted(FRAMES.glob("[0-9][0-9][0-9][0-9][0-9].jpg"))
    for f in frame_files:
        put(add_caption(Image.open(f).convert("RGB")))
    e = end_card(meta)
    for _ in range(FPS * 3): put(e)
    proc.stdin.close(); rc = proc.wait()
    if rc != 0: raise SystemExit(f"ffmpeg rc={rc}")
    info = {
        "video": str(OUT), "width": W, "height": H, "fps": FPS,
        "seconds": round(n / FPS, 2), "frames": n,
        "source": meta["source"], "match_rate": meta["rate"], "match_over": meta["over"],
        "match_frames": meta["frames"], "final": meta["final"],
        "urdf_preview": str(BASE / "urdf_br_mesh_preview.png"),
        "note": "Original Nuwa-R1-V4 web logic competition scene; NOT MuJoCo physics closed loop; NOT real robot",
    }
    (BASE / "demo_meta.json").write_text(json.dumps(info, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(info, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
