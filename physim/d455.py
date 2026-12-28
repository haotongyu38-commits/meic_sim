# -*- coding: utf-8 -*-
"""D455 单前置相机：同一份 sensor_extrinsics.yaml 驱动 RGB/对齐深度渲染与内参。

- 只有一台前向 D455（用户要求单前置）；640x480 与 848x480 共用同一个安装位姿。
- 输出：rgb (H,W,3 uint8)、depth_m (H,W float32, 无效像素 NaN)、valid (H,W bool)、
  fx/fy/cx/cy、光学帧名。深度单位 m（沿光轴），无效=不足 near 或超过 far。
- 这是仿真渲染，不是实车 D455 的帧率/曝光/镜头畸变；畸变沿用针孔配置（待实测模型）。
"""
from __future__ import annotations

import numpy as np

from .sensor_extrinsics import load_sensor_extrinsics


def camera_config_for(width: int, height: int, ext=None):
    ext = ext or load_sensor_extrinsics()
    for name, c in ext["cameras"].items():
        if int(c["width"]) == int(width) and int(c["height"]) == int(height):
            return name, c
    raise ValueError(f"no D455 camera config for {width}x{height}")


def render_d455(model, data, *, width: int = 640, height: int = 480, ext=None):
    """Render RGB + aligned metric depth from the single front D455 camera."""
    import mujoco as mj
    ext = ext or load_sensor_extrinsics()
    name, c = camera_config_for(width, height, ext)
    renderer = mj.Renderer(model, height=int(height), width=int(width))
    # group 3 is the collision-only field when the web arena is loaded -> do not draw it
    opt = mj.MjvOption()
    opt.geomgroup[3] = 0
    try:
        renderer.update_scene(data, camera=c.get("mujoco_camera", "d455_color"), scene_option=opt)
        rgb = renderer.render().copy()
        renderer.enable_depth_rendering()
        # update_scene again after mode switch (MuJoCo renderer state)
        renderer.update_scene(data, camera=c.get("mujoco_camera", "d455_color"), scene_option=opt)
        depth = np.asarray(renderer.render(), dtype=np.float32).copy()
    finally:
        try:
            renderer.close()
        except Exception:  # noqa: BLE001
            pass
    near, far = float(c.get("near_m", 0.05)), float(c.get("far_m", 8.0))
    valid = np.isfinite(depth) & (depth >= near) & (depth <= far)
    depth_m = np.where(valid, depth, np.nan).astype(np.float32)
    return {
        "camera": name, "frame": c["frame"], "model": c.get("model", "D455"),
        "width": int(width), "height": int(height), "hz": c.get("hz"),
        "fx": float(c["fx"]), "fy": float(c["fy"]),
        "cx": float(c["cx"]), "cy": float(c["cy"]),
        "rgb": rgb, "depth_m": depth_m, "valid": valid,
        "near_m": near, "far_m": far,
        "aligned": bool(c.get("depth") == "aligned"),
    }


def project_pixel(point_optical_m, cam):
    """Project an optical-frame point (x right, y down, z forward) to a pixel."""
    x, y, z = [float(v) for v in point_optical_m]
    if z <= 0:
        return None
    return (cam["fx"] * x / z + cam["cx"], cam["fy"] * y / z + cam["cy"], z)
