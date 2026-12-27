# -*- coding: utf-8 -*-
"""P08/P10 临时传感器外参 reader（用户授权：先自定义 provisional 值）。

本文件不把 provisional 值标成 surveyed；测试会强制检查 status 与相机朝向等。
后续用户提供 D455/MID360/IMU 实测外参时，只改 config/sensor_extrinsics.yaml。
"""
from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, List

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_PATH = ROOT / "config/sensor_extrinsics.yaml"


def load_sensor_extrinsics(path=None) -> Dict[str, Any]:
    p = Path(path) if path else DEFAULT_PATH
    data = yaml.safe_load(p.read_text(encoding="utf-8"))
    if data.get("schema") != "meic_sim.sensor_extrinsics.v1":
        raise ValueError("unsupported sensor extrinsics schema")
    if data.get("frame") != "base_link":
        raise ValueError("sensor extrinsics must be expressed in base_link")
    for name in ("imu_link", "d455_optical_link", "mid360_link"):
        f = data.get("frames", {}).get(name)
        if f is None:
            raise ValueError(f"missing frame {name}")
        if f.get("parent") != "base_link":
            raise ValueError(f"{name} parent must be base_link")
        for k in ("xyz_m", "rpy_rad"):
            v = f.get(k)
            if not (isinstance(v, (list, tuple)) and len(v) == 3
                    and all(isinstance(x, (int, float)) and math.isfinite(x) for x in v)):
                raise ValueError(f"{name}.{k} must be three finite numbers")
    return data


def rpy_matrix(rpy):
    r, p, y = [float(v) for v in rpy]
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]]
    Ry = [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
    Rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]
    def mm(A, B):
        return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return mm(mm(Rz, Ry), Rx)


def camera_fovy_deg(cam: Dict[str, Any]) -> float:
    """MuJoCo camera fovy from vertical intrinsics (cy/fy); independent of resolution x."""
    return math.degrees(2.0 * math.atan(float(cam["cy"]) / float(cam["fy"])))


def camera_xyaxes(cam_frame: Dict[str, Any]) -> str:
    """MuJoCo camera x/y axes from the optical frame: x=right, y=up=-optical y.

    Optical z = forward. MuJoCo camera looks along local -z, so local z = -forward.
    """
    R = rpy_matrix(cam_frame["rpy_rad"])
    # columns of R = optical x(right), y(down), z(forward) in base coords
    x_axis = [R[i][0] for i in range(3)]
    up = [-R[i][1] for i in range(3)]
    return " ".join(f"{v:.7f}" for v in (x_axis + up))


def validate_sensor_extrinsics(data: Dict[str, Any]) -> List[str]:
    errors = []
    if data.get("status") != "provisional_user_authorized":
        errors.append("status must remain provisional_user_authorized until measured")
    R = rpy_matrix(data["frames"]["d455_optical_link"]["rpy_rad"])
    fwd = [R[i][2] for i in range(3)]
    if abs(fwd[0] - 1.0) > 1e-6 or abs(fwd[1]) > 1e-6 or abs(fwd[2]) > 1e-6:
        errors.append(f"D455 optical z(forward) should be +body x, got {fwd}")
    # intrinsics sane and square pixels
    for name, c in data.get("cameras", {}).items():
        if c.get("frame") != "d455_optical_link":
            errors.append(f"{name}: frame must be d455_optical_link")
        if c["fx"] <= 0 or c["fy"] <= 0 or c["width"] <= 0 or c["height"] <= 0:
            errors.append(f"{name}: invalid dimensions/intrinsics")
        if abs(c["fx"] - c["fy"]) > 1e-6:
            errors.append(f"{name}: D455 config assumes fx=fy")
        if abs(c["cx"] - c["width"] / 2) > 0.5 or abs(c["cy"] - c["height"] / 2) > 0.5:
            errors.append(f"{name}: principal point not at image centre")
        if not (0 < camera_fovy_deg(c) < 170):
            errors.append(f"{name}: invalid fovy")
    # sensor origins inside safe robot envelope and not inside chassis volume
    px = data["frames"]["d455_optical_link"]["xyz_m"]
    px_l = data["frames"]["mid360_link"]["xyz_m"]
    imu = data["frames"]["imu_link"]["xyz_m"]
    if not (px[0] > 0.25 and px[2] > 0.083):
        errors.append(f"D455 must be forward+above chassis top; got {px}")
    if not (px_l[2] > 0.083 and abs(px_l[0]) <= 0.4 and abs(px_l[1]) <= 0.35):
        errors.append(f"MID360 origin out of envelope; got {px_l}")
    if abs(imu[0]) > 0.31 or abs(imu[1]) > 0.3 or not (0 < imu[2] < 0.3):
        errors.append(f"IMU origin out of envelope; got {imu}")
    lidar_origin = data.get("lidar", {}).get("scan_origin_in_base_m")
    if lidar_origin is not None and any(abs(a - b) > 1e-9 for a, b in zip(lidar_origin, px_l)):
        errors.append("lidar.scan_origin_in_base_m must match mid360_link xyz_m")
    return errors


def summary(data=None):
    data = data or load_sensor_extrinsics()
    return {
        "status": data.get("status"),
        "frames": {k: {"xyz_m": v["xyz_m"], "rpy_rad": v["rpy_rad"]}
                   for k, v in data["frames"].items()},
        "cameras": {k: {"w": v["width"], "h": v["height"], "fovy_deg": round(camera_fovy_deg(v), 4),
                        "fx": v["fx"], "fy": v["fy"]} for k, v in data["cameras"].items()},
        "lidar_hz": data["lidar"]["hz"], "imu_hz": data["imu"]["hz"],
        "validation_errors": validate_sensor_extrinsics(data),
    }


if __name__ == "__main__":
    import json
    print(json.dumps(summary(), ensure_ascii=False, indent=2))
