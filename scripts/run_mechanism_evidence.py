#!/usr/bin/env python3
"""Capture bench results and optionally render the actual MuJoCo frames."""

import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from physim.contact_stairs import run_contact_stairs
from physim.wrist_contact import run_wrist_fixture


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--video", type=Path, help="Optional silent MP4 of both climbs and the wrist fixture")
    parser.add_argument("--require-stairs", action="store_true")
    args = parser.parse_args()
    if args.video and args.output is None:
        parser.error("--video requires --output so its evidence is retained")
    encoder = None
    renderers = {}
    count = 0
    if args.video:
        import mujoco as mj
        from PIL import Image, ImageDraw, ImageFont
        from physim.competition import scene_option

        w, h = 1000, 600
        size = f"{w}x{h}"
        args.video.parent.mkdir(parents=True, exist_ok=True)
        encoder = subprocess.Popen(
            ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", size, "-r", "10", "-i", "-", "-an", "-c:v", "libx264",
             "-pix_fmt", "yuv420p", str(args.video)], stdin=subprocess.PIPE,
        )
        font = ImageFont.load_default(size=19)
        title_font = ImageFont.load_default(size=25)

        def write_frame(model, data, title, note, footer, *, final=False):
            nonlocal count
            count += 1
            if count % 5 and not final:
                return
            if title not in renderers:
                renderers[title] = mj.Renderer(model, height=h, width=w)
            renderer = renderers[title]
            camera = mj.MjvCamera()
            camera.type = mj.mjtCamera.mjCAMERA_FREE
            pos = data.xpos[model.body("base").id]
            wrist_view = "Wrist" in title
            camera.lookat[:] = [pos[0] + (.27 if wrist_view else 0.), pos[1], pos[2] + (.36 if wrist_view else .05)]
            camera.distance = 1.79 if wrist_view else 1.78
            camera.azimuth = 82. if wrist_view else 14.
            camera.elevation = -12. if wrist_view else -16.
            renderer.update_scene(data, camera=camera, scene_option=scene_option(show_collision=True))
            renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = False
            # Tint visible contact geometry without altering the collision model.
            for i in range(renderer.scene.ngeom):
                g = renderer.scene.geoms[i]
                if g.objtype != mj.mjtObj.mjOBJ_GEOM or g.objid < 0:
                    continue
                name = model.geom(g.objid).name
                if "perimeter_wall" in name:
                    g.rgba[3] = 0.
                elif name.startswith("main_tire"):
                    g.rgba[:] = [.19, .27, .36, 1.]
                elif name.startswith("climb_") and name.endswith("_tire"):
                    g.rgba[:] = [.89, .48, .12, 1.]
                elif name == "base_collision":
                    g.rgba[:] = [.13, .46, .62, 1.]
                elif "step" in name or "l2_solid" in name:
                    g.rgba[:] = [.63, .66, .7, 1.]
            im = Image.fromarray(renderer.render())
            draw = ImageDraw.Draw(im)
            draw.rectangle((0, 0, w, 67), fill=(17, 24, 39))
            draw.rectangle((0, h - 61, w, h), fill=(17, 24, 39))
            draw.text((18, 12), title, font=title_font, fill=(250, 250, 250))
            draw.text((18, 42), note, font=font, fill=(170, 220, 250))
            draw.text((18, h-38), footer, font=font, fill=(252, 230, 175))
            encoded = im.tobytes()
            for _ in range(12 if final else 1):
                encoder.stdin.write(encoded)

    def stairs(section):
        def frame(model, data, row):
            main = ", ".join(f"{f:.0f}" for f in row["wheel_load_n"][:4])
            aux = ", ".join(f"{f:.0f}" for f in row["wheel_load_n"][4:])
            final = row["outcome"] != "RUNNING"
            label = row["phase"] if not final else f'{row["outcome"]}: {row["reason"] or "verified"}'
            write_frame(model, data, f"{section.upper()} | stair contact bench",
                        f'{row["t"]:.2f} s | {label} | pitch {row["pitch_rad"]:+.3f} rad',
                        f"Vertical contact load (N)   Main [{main}]   Center [{aux}]", final=final)
        return run_contact_stairs(section, observer=frame if encoder else None)

    def wrist_frame(model, data, stage):
        write_frame(model, data, "Wrist | 200 mm cap fixture",
                    f'{data.time:.2f} s | {stage}',
                    "Friction jaws and wrist servo | Physical contact fixture")

    try:
        runs = [stairs(section) for section in ("entry", "upper")]
        wrist = run_wrist_fixture(observer=wrist_frame if encoder else None)
    finally:
        for r in renderers.values():
            r.close()
        if encoder:
            encoder.stdin.close()
            if encoder.wait() != 0:
                raise RuntimeError("ffmpeg failed to encode mechanism evidence")
    result = {"stairs": runs, "wrist": wrist}
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    for r in runs:
        frames = r["trace"]
        print(json.dumps({"section": r["section"], "outcome": r["outcome"], "reason": r["reason"],
                          "steps_verified": len(r["steps_verified"]), "steps_required": r["steps_required"],
                          "peak_center_support_n": max(sum(f["wheel_load_n"][4:]) for f in frames),
                          "peak_pitch_rad": max(abs(f["pitch_rad"]) for f in frames),
                          "peak_z_m": max(f["base_xyz"][2] for f in frames)}))
    print(json.dumps({"wrist_success": wrist["success"], "wrist_reason": wrist["reason"],
                      "cap_rzz_final": wrist.get("rzz_final")}))
    return int(not wrist["success"] or (args.require_stairs and any(r["outcome"] != "DONE" for r in runs)))


if __name__ == "__main__":
    sys.exit(main())
