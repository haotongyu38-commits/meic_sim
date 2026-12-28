#!/usr/bin/env python3
"""Plot recorded path and tracking metrics from scripts/run_terrain_evidence.py."""

import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.font_manager import FontProperties


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("up", type=Path)
    ap.add_argument("down", type=Path)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    colors = dict(grid="#D3DEE9", ink="#172B3B", plan="#1879B1", up="#BE633B", down="#587139", estimate="#6F4EA2")
    font_path = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    font = FontProperties(fname=font_path) if font_path.is_file() else FontProperties()
    chinese = font_path.is_file()
    records = [json.loads(p.read_text()) for p in (args.up, args.down)]
    fig = plt.figure(figsize=(14, 9), facecolor="#F4F7FB")
    gs = fig.add_gridspec(2, 2, left=.07, right=.95, top=.86, bottom=.11, hspace=.42, wspace=.25)
    terrain = fig.add_subplot(gs[0, 0], projection="3d", computed_zorder=False)
    cross = fig.add_subplot(gs[0, 1])
    speed = fig.add_subplot(gs[1, 0])
    yaw = fig.add_subplot(gs[1, 1])
    fig.text(.07, .954, "红方 BR 坡道路径与 MuJoCo 轨迹" if chinese else "Red BR ramp planning and simulated tracking",
             fontproperties=font, fontsize=24, color=colors["ink"])
    fig.text(.07, .907, "web_v4 碰撞场地 · 2.5D A* / 雷达支撑校验 / MEIC v2 四舵轮闭环"
             if chinese else "web_v4 collision field   /   Elevation A*   /   MEIC v2 dynamics",
             fontproperties=font, fontsize=12, color="#526879")
    zmap = np.asarray(records[0]["elevation"])
    terrain.scatter(zmap[:, 0], zmap[:, 1], zmap[:, 2], c=zmap[:, 2], s=5, cmap="Blues", alpha=.29, zorder=1)
    for i, rec in enumerate(records):
        col = colors["up" if i == 0 else "down"]
        label = "up" if i == 0 else "down"
        path = np.asarray(rec["path_2p5d"])
        frames = rec["frames"]
        xyz = np.asarray([f["xyz"] for f in frames])
        elapsed = np.asarray([f["time"] - frames[0]["time"] for f in frames])
        if i == 0:
            terrain.plot(*path.T, ls="--", lw=2.3, color=colors["plan"], label="A* (ground height)", zorder=4)
        terrain.plot(*xyz.T, lw=2.0, color=col, label=f"{label} (base center)", zorder=6-i)
        cross.plot(elapsed, np.array([f["offset"] for f in frames])*1000, lw=1.5,
                   color=col, label=f'{label} · {rec["metrics"]["outcome"]}')
        speed.plot(elapsed, [f["speed"] for f in frames], lw=1.4, color=col, label=label)
        signed = np.unwrap(np.asarray([f["heading_rad"] for f in frames]))
        ref = -np.pi/2 if i == 0 else np.pi/2
        yaw.plot(elapsed, np.rad2deg(np.arctan2(np.sin(signed-ref), np.cos(signed-ref))), lw=1.4, color=col)
    terrain.view_init(elev=22, azim=-26)
    terrain.set_box_aspect((1.1, 4.4, 1.05))
    terrain.set(xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)")
    terrain.set_xticks([-3.8, -3.5, -3.2])
    for ax, label, zh, en in (
            (terrain, "A", "高程地图和车体轨迹", "Elevation and base trajectory"),
            (cross, "B", "相对坡中线的横向误差", "Cross-track error"),
            (speed, "C", "车体速度，包括起停和收稳", "Measured base speed"),
            (yaw, "D", "相对坡道方向的航向误差", "Yaw error relative to ramp")):
        ax.set_title(f"{label}   {zh if chinese else en}", fontproperties=font, fontsize=13, loc="left", pad=13)
        if ax is not terrain:
            ax.set_xlabel("Simulation time (s)")
            ax.set_facecolor("#FAFCFE")
            ax.grid(color=colors["grid"], alpha=.8)
            for spine in ("right", "top"):
                ax.spines[spine].set_visible(False)
    cross.set_ylabel("mm")
    speed.set_ylabel("m/s")
    yaw.set_ylabel("deg")
    for ax in (terrain, cross, speed):
        ax.legend(frameon=False, fontsize=8, loc="upper left")
    fig.text(.07, .038,
             "数据来自 MuJoCo；A* 使用静态碰撞高程，局部控制使用带噪射线与轮速/IMU。此图由日志绘制，RViz2 可加载同一份数据。"
             if chinese else "MuJoCo data. A* uses the static collision elevation; local control uses LiDAR rays and wheel/IMU odometry.",
             fontproperties=font, fontsize=10, color="#526879")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=155)
    plt.close(fig)


if __name__ == "__main__":
    main()
