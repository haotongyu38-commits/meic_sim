from dataclasses import dataclass
from functools import lru_cache
import math

import numpy as np
from PIL import Image, ImageDraw, ImageFont


RESAMPLE = getattr(Image, "Resampling", Image)


SIZE = (1360, 820)
BG = "#0c1421"
CARD = "#142133"
BORDER = "#2a3c54"
TEXT = "#eef4ff"
MUTED = "#99aec7"
CYAN = "#56dae9"
AMBER = "#ffbd73"
GREEN = "#78dfab"
DIM = "#25364d"
MAP_PANEL = (570, 84, 1342, 736)

BUTTONS = {
    "lower": (18, 757, 57, 793),
    "layer": (66, 757, 202, 793),
    "higher": (211, 757, 250, 793),
    "capture": (264, 757, 397, 793),
    "anchor": (412, 757, 583, 793),
    "calibrate": (592, 757, 731, 793),
}


@lru_cache
def font(size, bold=False):
    try:
        return ImageFont.truetype(f"DejaVuSans{'-Bold' if bold else ''}.ttf", size)
    except OSError:
        return ImageFont.load_default()


def truncate(draw, value, width, style):
    if draw.textlength(value, font=style) <= width:
        return value
    while value and draw.textlength(value + "...", font=style) > width:
        value = value[:-1]
    return value + "..."


def text(draw, at, value, color=TEXT, size=14, bold=False, width=None):
    style = font(size, bold)
    if width:
        value = truncate(draw, value, width, style)
    draw.text(at, value, fill=color, font=style)


@dataclass(frozen=True)
class MapSpec:
    x_min: float
    y_min: float
    resolution: float
    height_edges: tuple

    def point(self, x, y, rows, cols, box):
        x0, y0, x1, y1 = box
        return (x0 + (x - self.x_min) / (cols * self.resolution) * (x1 - x0),
                y1 - (y - self.y_min) / (rows * self.resolution) * (y1 - y0))


def fit_box(box, width, height):
    x0, y0, x1, y1 = box
    scale = min((x1 - x0) / width, (y1 - y0) / height)
    w, h = max(1, round(width * scale)), max(1, round(height * scale))
    x, y = (x0 + x1 - w) // 2, (y0 + y1 - h) // 2
    return x, y, x + w, y + h


def map_pixels(cells, layer):
    if layer == -1:
        # Known color at any height has priority over geometry with no color.
        # Within each evidence type the highest observed layer wins.
        order = np.arange(cells.shape[0], dtype=np.int32)[:, None, None]
        occupied = cells[..., 3] > 0
        color = cells[..., 4] > 0
        rank = np.where(occupied, order + 1 + color * cells.shape[0], 0)
        indices = rank.argmax(axis=0)
        rows, cols = np.indices(indices.shape)
        chosen = cells[indices, rows, cols]
    else:
        chosen = cells[layer]
    occupied = chosen[..., 3] > 0
    colored = occupied & (chosen[..., 4] > 0)
    pixels = np.full_like(chosen[..., :3], (13, 25, 39))
    pixels[occupied] = (89, 110, 132)
    gain = 0.45 + 0.55 * chosen[..., 6][colored][:, None].astype(np.float32) / 255
    pixels[colored] = (chosen[..., :3][colored] * gain).astype(np.uint8)
    return pixels[::-1], int(occupied.sum()), int(colored.sum())


def draw_camera(canvas, draw, box, title, details, frame, placeholder):
    x0, y0, x1, y1 = box
    draw.rounded_rectangle(box, radius=12, fill=CARD, outline=BORDER)
    text(draw, (x0 + 15, y0 + 10), title, size=17, bold=True)
    text(draw, (x0 + 15, y0 + 34), details, color=MUTED, size=12, width=x1 - x0 - 28)
    content = (x0 + 12, y0 + 57, x1 - 12, y1 - 12)
    draw.rectangle(content, fill=BG)
    if frame is None:
        text(draw, (x0 + 26, (y0 + y1) // 2), placeholder, MUTED, 13, width=x1 - x0 - 50)
    else:
        image = Image.fromarray(frame)
        x, y, right, bottom = fit_box(content, *image.size)
        canvas.paste(image.resize((right - x, bottom - y), RESAMPLE.BILINEAR), (x, y))


def draw_map(canvas, draw, cells, spec, layer, pose, targets):
    x0, y0, x1, y1 = MAP_PANEL
    draw.rounded_rectangle(MAP_PANEL, radius=12, fill=CARD, outline=BORDER)
    text(draw, (x0 + 16, y0 + 10), "FIELD / BIRD'S-EYE VIEW", size=17, bold=True)
    if cells is None:
        text(draw, (x0 + 17, y0 + 41), "Waiting for registered MID360 points and field TF", MUTED)
        return
    if layer >= cells.shape[0]:
        layer = -1
    rows, cols = cells.shape[1:3]
    pixels, occupied, colored = map_pixels(cells, layer)
    layer_text = "Combined view"
    if layer != -1:
        if len(spec.height_edges) == cells.shape[0] + 1:
            low, high = spec.height_edges[layer:layer + 2]
            layer_text = f"Layer {layer + 1} / {cells.shape[0]}    {low:.2f}-{high:.2f} m"
        else:
            layer_text = f"Layer {layer + 1} / {cells.shape[0]}"
    text(draw, (x0 + 16, y0 + 36),
         f"{layer_text}   |   {colored:,} colored / {occupied:,} occupied cells", MUTED, 13)

    box = fit_box((x0 + 28, y0 + 65, x1 - 18, y1 - 52), cols, rows)
    left, top, right, bottom = box
    canvas.paste(Image.fromarray(pixels).resize(
        (right - left, bottom - top), RESAMPLE.NEAREST), (left, top))
    draw.rectangle(box, outline=BORDER)
    x_end = spec.x_min + cols * spec.resolution
    y_end = spec.y_min + rows * spec.resolution
    # Keep very large arenas legible without drawing hundreds of ticks.
    step = max(1, math.ceil(max(x_end - spec.x_min, y_end - spec.y_min) / 12))
    for x in range(math.ceil(spec.x_min / step) * step, math.ceil(x_end), step):
        px, _ = spec.point(x, 0, rows, cols, box)
        if left <= px < right:
            draw.line((px, top, px, bottom), fill="#21364b")
            text(draw, (px + 3, bottom + 3), str(x), MUTED, 10)
    for y in range(math.ceil(spec.y_min / step) * step, math.ceil(y_end), step):
        _, py = spec.point(0, y, rows, cols, box)
        if top < py <= bottom:
            draw.line((left, py, right, py), fill="#21364b")
            text(draw, (left - 24, py - 6), str(y), MUTED, 10)
    for name, (x, y, _) in targets.items():
        px, py = spec.point(x, y, rows, cols, box)
        if left <= px < right and top <= py < bottom:
            draw.ellipse((px - 4, py - 4, px + 4, py + 4), outline=AMBER, width=2)
            text(draw, (px + 7, py - 7), name, AMBER, 11, width=max(10, right - px - 7))
    if pose is not None and all(map(math.isfinite, pose)):
        x, y, yaw = pose
        px, py = spec.point(x, y, rows, cols, box)
        if left <= px < right and top <= py < bottom:
            front = (px + 18 * math.cos(yaw), py - 18 * math.sin(yaw))
            draw.line((px, py, *front), fill=CYAN, width=3)
            draw.ellipse((px - 6, py - 6, px + 6, py + 6), fill=CYAN, outline=BG, width=2)
            text(draw, (px + 8, py + 5), "BR", CYAN, 12, True)
    text(draw, (x0 + 18, y1 - 24),
         "X right / Y up (m)   >   Gray: LiDAR only    Dark: unknown    Amber: target", MUTED, 12)


def render_dashboard(raw, projection, cells, spec, layer, pose, targets, status, decision, anchor,
                     capture_enabled, message, *, rgb_details="Latest color frame",
                     calibration_enabled=True):
    canvas = Image.new("RGB", SIZE, BG)
    draw = ImageDraw.Draw(canvas)
    text(draw, (18, 12), "MEIC  /  BR DEBUG", size=26, bold=True)
    for i, (name, value, color) in enumerate(status):
        x = 350 + i * 158
        draw.rounded_rectangle((x, 17, x + 148, 49), radius=7, fill=CARD, outline=BORDER)
        text(draw, (x + 7, 25), f"{name}  {value}", color, 11, True, 133)
    text(draw, (19, 54), f"Policy: {decision}", CYAN, 13, width=1320)

    draw_camera(canvas, draw, (18, 84, 554, 402), "D455 / RGB",
                rgb_details, raw, "Waiting for D455 color images")
    draw_camera(canvas, draw, (18, 418, 554, 736), "RGB + MID360 PROJECTION",
                "Cyan: accepted    Amber: rejected    Compare against the tower edges",
                projection, "Waiting for matching cloud, CameraInfo and camera TF")
    draw_map(canvas, draw, cells, spec, layer, pose, targets)

    actions = {
        "lower": "< [", "layer": "All layers  [A]" if layer == -1 else f"Layer {layer + 1}  [A]",
        "higher": "> ]", "capture": "Capture  [S]", "anchor": anchor or "No TF anchors",
        "calibrate": "Set start TF  [C]",
    }
    for name, box in BUTTONS.items():
        active = (name not in ("capture", "anchor", "calibrate")
                  or (name == "capture" and capture_enabled)
                  or (name in ("anchor", "calibrate") and anchor is not None and calibration_enabled))
        draw.rounded_rectangle(box, radius=7, fill=DIM if active else CARD, outline=BORDER)
        text(draw, (box[0] + 8, box[1] + 9), actions[name], TEXT if active else MUTED,
             13, active, box[2] - box[0] - 16)
    text(draw, (745, 765), message, MUTED, 13, width=598)
    return canvas
