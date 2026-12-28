"""Generate V4 ROS parameters from the same mount data as the simulator."""
from pathlib import Path
import sys
import math
import numpy as np
import yaml
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from physim.sensor_extrinsics import load_sensor_extrinsics, rpy_matrix


def parameters():
    ext = load_sensor_extrinsics()
    def pose(name):
        frame = ext["frames"][name]
        return np.asarray(rpy_matrix(frame["rpy_rad"])), np.asarray(frame["xyz_m"])
    ri, ti = pose("imu_link")
    rl, tl = pose("mid360_link")
    rc, tc = pose("d455_optical_link")
    if not np.allclose([ri,rl], [np.eye(3)]*2):
        raise ValueError("Update MJCF sensor site rotations before changing IMU or lidar RPY")
    cfg = yaml.safe_load((ROOT/"fastlivo/config/mid_360.yaml").read_text())
    p = cfg["/**"]["ros__parameters"]
    p["use_sim_time"] = True
    p["common"]["img_topic"] = "/camera/front/color/image_raw"
    p["extrin_calib"] = dict(extrinsic_T=(ri.T@(tl-ti)).tolist(),
                             extrinsic_R=(ri.T@rl).ravel().tolist(),
                             Rcl=(rc.T@rl).round(14).ravel().tolist(),
                             Pcl=(rc.T@(tl-tc)).round(14).tolist())
    p["time_offset"]["img_time_offset"] = 0.
    p["pcd_save"]["pcd_save_en"] = False
    p["preprocess"]["blind"] = ext["lidar"]["range_m"][0]
    cam = ext["cameras"]["d455_848x480"]
    p["camera"] = dict(model="Pinhole", scale=1., d0=0., d1=0., d2=0., d3=0.,
                       **{k:cam[k] for k in ("width","height","fx","fy","cx","cy")})
    for axis, size, f in [("horizontal","width","fx"),("vertical","height","fy")]:
        p["publish"]["fov_"+axis] = math.degrees(2*math.atan(cam[size]/(2*cam[f])))
    return cfg


if __name__ == "__main__":
    print(yaml.safe_dump(parameters(), sort_keys=False))
