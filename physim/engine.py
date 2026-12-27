# -*- coding: utf-8 -*-
"""物理仿真引擎（复用 nuwa_robotics 的 MuJoCo 场景 + 传感器 + 虚拟机器人）。

**不重新建模**场地和机器人，直接复用开源包
``/data/workspace/nuwa_robotics/mujoco/nuwa_simulator.py``（物理场地
``nuwa_go2_field.xml`` + 双 Go2 + 相机 + MID360 雷达 + IMU）。

本模块只做两件事：
1. 把逻辑层残局（meic_sim 的 scenario.json，来自 Nuwa-R1 match.js 的塔层序/位姿）
   注入物理场景 XML，再加载：设置 TR/BR 位姿、把塔的块/塔顶放到对应位置。
2. 提供 step()/observe_*() 复用现有传感器输出。

坐标约定：Nuwa-R1 (x 东, z 南, y 上) -> MuJoCo (x 东, y 北=-z, z 上)。
"""
from __future__ import annotations

import importlib.util
import os
import tempfile
from pathlib import Path

import mujoco
import numpy as np

NUWA_ROOT = Path("/data/workspace/nuwa_robotics")


def _load_nuwa_simulator():
    """按文件路径加载开源 nuwa_simulator.py，避免与 PyPI 的 mujoco 包名冲突。"""
    spec = importlib.util.spec_from_file_location(
        "meic_nuwa_simulator", str(NUWA_ROOT / "mujoco/nuwa_simulator.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


nsim = _load_nuwa_simulator()
Simulator = nsim.Simulator

# 塔位与 Nuwa-R1/src/match.js 的 makeTowers 一致（Nuwa 坐标：x 东, z 南）。
TOWERS = []
for _z in (1, -1):
    for _x in (-1, 0, 1):
        TOWERS.append(dict(x=_x * 2.7, z=_z * 2.7, level=1))
    for _x in (-1, 1):
        TOWERS.append(dict(x=_x * 1.25, z=_z * 1.25, level=2))

BLOCK = 0.35   # 大块 350mm
CAP = 0.20     # 塔顶 200mm
SCENE = NUWA_ROOT / "mujoco/nuwa_go2_field.xml"


def _nuwa_to_mujoco(x_n, z_n):
    return float(x_n), float(-z_n)


def _tower_block_xml(name, x, y, z, size, rgba):
    return (
        '    <body name="%s" pos="%.4f %.4f %.4f">\n'
        '      <geom type="box" size="%.4f %.4f %.4f" rgba="%.3f %.3f %.3f %.2f"'
        ' contype="1" conaffinity="1"/>\n'
        '    </body>\n' % (name, x, y, z, size / 2, size / 2, size / 2,
                          rgba[0], rgba[1], rgba[2], rgba[3]))


def _inject_towers(xml_text: str, towers: list) -> str:
    """把残局的塔层序注入 worldbody（静态方块，供相机/雷达/碰撞）。"""
    blocks = []
    for ti, tower in enumerate(towers):
        x, y = _nuwa_to_mujoco(TOWERS[ti]["x"], TOWERS[ti]["z"])
        base = 0.9 if tower["level"] == 2 else 0.6
        for layer, color in enumerate(tower.get("parts", [])):
            size = CAP if layer == 2 else BLOCK
            z = base + (0.175 if layer == 0 else (0.525 if layer == 1 else 0.70))
            rgba = (0.82, 0.20, 0.20, 1) if color == "red" else (0.13, 0.37, 0.92, 1)
            blocks.append(_tower_block_xml("endgame_t%dl%d" % (ti, layer), x, y, z, size, rgba))
    inject = '\n  <!-- endgame towers (injected by meic_sim) -->\n' + ''.join(blocks)
    return xml_text.replace('</worldbody>', inject + '\n</worldbody>')


class PhysicalEngine:
    def __init__(self, headless=True):
        os.environ.setdefault("NUWA_HEADLESS", "1" if headless else "0")
        os.environ.setdefault("NUWA_NATIVE_LIDAR", "0")  # 无 mujoco_lidar，走兼容射线
        self._scene_path = None
        self.sim = Simulator()  # 先加载原始场景
        self.model, self.data = self.sim.model, self.sim.data

    def _reload(self, xml_text: str):
        """用注入塔块后的 XML 重建 Simulator（复用其传感器/相机/雷达/策略）。"""
        if self._scene_path:
            try:
                os.unlink(self._scene_path)
            except OSError:
                pass
        fd, self._scene_path = tempfile.mkstemp(suffix=".xml")
        with os.fdopen(fd, "w") as f:
            f.write(xml_text)
        nsim.SCENE = Path(self._scene_path)
        if hasattr(self.sim, "stop"):
            self.sim.stop.set()
        try:
            self.sim.sock.close()  # 释放 UDP 8765，供新实例复用
        except Exception:
            pass
        self.sim = Simulator()
        self.model, self.data = self.sim.model, self.sim.data

    def reset_from_snapshot(self, snapshot: dict):
        towers = snapshot.get("towers", [])
        xml_text = SCENE.read_text()
        xml_text = _inject_towers(xml_text, towers)
        self._reload(xml_text)
        # 设置 TR/BR 位姿
        for side in ("red", "blue"):
            for role in ("br", "tr"):
                r = snapshot[side][role]
                self._set_robot_pose(("br" if role == "br" else "tr"), r["x"], r["z"], r["yaw"])
        mujoco.mj_forward(self.model, self.data)
        for _ in range(10):
            mujoco.mj_step(self.model, self.data)

    def _set_robot_pose(self, prefix, x_n, z_n, yaw_n):
        jname = prefix + "_floating_base_joint"
        try:
            qadr = self.model.jnt_qposadr[self.model.joint(jname).id]
        except KeyError:
            return
        x, y = _nuwa_to_mujoco(x_n, z_n)
        self.data.qpos[qadr:qadr + 3] = [x, y, 0.32]
        self.data.qpos[qadr + 3:qadr + 7] = [np.cos(yaw_n / 2), 0, 0, np.sin(yaw_n / 2)]
        self.sim.free_qpos[prefix] = int(qadr)

    def step(self, n=1):
        for _ in range(n):
            mujoco.mj_step(self.model, self.data)

    def observe_br_pose(self):
        qadr = self.model.jnt_qposadr[self.model.joint("br_floating_base_joint").id]
        x, y, _ = self.data.qpos[qadr:qadr + 3]
        q = self.data.qpos[qadr + 3:qadr + 7]
        yaw = float(np.arctan2(2 * q[3] * q[0], 1 - 2 * q[3] ** 2))
        return dict(x=float(x), z_nuwa=float(-y), yaw=yaw)

    def observe_lidar(self, robot="tr"):
        return np.asarray(self.sim._lidar(robot), dtype=np.float32)

    def observe_imu(self, robot="br"):
        ang = self.data.sensor("%s_imu_ang_vel" % robot).data.copy()
        lin = self.data.sensor("%s_imu_lin_acc" % robot).data.copy()
        return dict(ang_vel=ang, lin_acc=lin)

    def observe_camera(self):
        with mujoco.Renderer(self.model, height=480, width=640) as r:
            mujoco.mj_forward(self.model, self.data)
            r.update_scene(self.data, camera="br_camera")
            return r.render()


if __name__ == "__main__":
    import argparse
    import json
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", help="scenario.json 路径")
    args = ap.parse_args()
    eng = PhysicalEngine()
    if args.scenario:
        eng.reset_from_snapshot(json.loads(Path(args.scenario).read_text()))
        print("BR pose:", eng.observe_br_pose())
        lidar = eng.observe_lidar("tr")
        print("LiDAR points:", lidar.shape)
        img = eng.observe_camera()
        print("Camera:", img.shape, img.dtype)
