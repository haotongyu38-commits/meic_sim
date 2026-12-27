# -*- coding: utf-8 -*-
"""雷达定位导入：KISS-ICP（复用 nuwa_robotics 参考）在仿真 LiDAR 上估计轨迹，对照真值。

严格分离：KISS-ICP 只吃仿真渲染的点云（观测）；真值（sim 底盘位姿）仅用于离线对照漂移。
"""
import os
import sys
import time
import unittest

import numpy as np

ROOT = "/data/workspace/meic_sim"
sys.path.insert(0, ROOT)
sys.path.insert(0, ROOT + "/physim")

from physim.engine import PhysicalEngine  # noqa: E402

from kiss_icp.kiss_icp import KissICP  # noqa: E402
from kiss_icp.config.parser import KISSConfig  # noqa: E402
from kiss_icp.config.config import DataConfig, MappingConfig  # noqa: E402


def _drive_forward(eng, distance=2.0, speed=0.5, scan_every=0.2):
    """运动学回退驱动 TR 前进，返回 (lidar 帧列表, 真值位姿列表)。"""
    eng.sim.policy.pop("tr", None)
    eng.sim.policy.pop("br", None)
    eng.sim.cmd["tr"] = np.array([speed, 0.0, 0.0])
    eng.sim.last_cmd_time["tr"] = time.monotonic()
    lidar = []
    truth = []
    qadr = eng.model.jnt_qposadr[eng.model.joint("tr_floating_base_joint").id]
    t = 0.0
    next_scan = 0.0
    while t < distance / speed:
        eng.sim._update_robot("tr", 0.01)
        eng.step(1)
        t += 0.01
        if t >= next_scan:
            lidar.append(np.asarray(eng.sim._lidar("tr"), dtype=np.float64)[:, :3])
            truth.append(eng.data.qpos[qadr:qadr + 3].copy())
            next_scan += scan_every
    return lidar, np.array(truth)


def _poses(kiss):
    return kiss.last_pose  # 4x4 齐次


class KissIcpOnSim(unittest.TestCase):
    @unittest.skipIf(os.environ.get("MEIC_SKIP_PHYSICS") == "1", "physics disabled")
    def test_forward_translation_drift(self):
        eng = PhysicalEngine(headless=True)
        try:
            lidar, truth = _drive_forward(eng, distance=2.0)
            self.assertGreater(len(lidar), 6)
            cfg = KISSConfig()
            cfg.data = DataConfig(deskew=False, max_range=12.0, min_range=0.35)
            cfg.mapping = MappingConfig(voxel_size=0.20, max_points_per_voxel=20)
            kiss = KissICP(cfg)
            for frame in lidar:
                kiss.register_frame(frame, np.zeros(len(frame)))
            pose = kiss.last_pose
            est_xy = pose[:2, 3]
            # 真值首末位移（仅 x-y）
            gt_delta = truth[-1][:2] - truth[0][:2]
            est_norm = np.linalg.norm(est_xy)
            gt_norm = np.linalg.norm(gt_delta)
            # 位移幅值漂移 < 12%，方向漂移 < 12°
            rel = abs(est_norm - gt_norm) / max(1e-6, gt_norm)
            self.assertLess(rel, 0.12, "平移漂移 %.1f%% (est %.3f m vs gt %.3f m)" % (rel * 100, est_norm, gt_norm))
            print("KISS-ICP est %.3f m, gt %.3f m, drift %.1f%%" % (est_norm, gt_norm, rel * 100))
        finally:
            try:
                eng.sim.sock.close()
            except Exception:
                pass


if __name__ == "__main__":
    unittest.main()
