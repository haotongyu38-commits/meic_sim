#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""meic_sim doctor：按 logic / physics / vision / ros 四类逐项报告可用能力。

只检查、不修改；不打开真实串口、不启动 ROS、不联网。
退出码：0 无 FAIL；1 有 FAIL；3 仅有 BLOCKED（可用 --allow-blocked 变 0）。
"""
from __future__ import annotations

import argparse
import importlib
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _probe(name, fn):
    try:
        detail = fn()
        if isinstance(detail, tuple):
            status, info = detail
        else:
            status, info = ("PASS" if detail is not False else "FAIL"), detail
        return {"name": name, "status": status, "detail": info}
    except Exception as exc:  # noqa: BLE001
        return {"name": name, "status": "FAIL", "detail": f"{type(exc).__name__}: {str(exc)[:300]}"}


def _missing(detail):
    return ("BLOCKED", detail)


def _optional_module(name):
    try:
        m = importlib.import_module(name)
        return {"name": f"python:{name}", "status": "PASS", "detail": getattr(m, "__version__", "ok")}
    except ModuleNotFoundError as exc:
        return {"name": f"python:{name}", "status": "BLOCKED", "detail": f"未安装 ({exc})"}
    except Exception as exc:  # noqa: BLE001
        return {"name": f"python:{name}", "status": "FAIL", "detail": f"{type(exc).__name__}: {str(exc)[:200]}"}


def check_logic():
    checks = []
    node = shutil.which("node")
    checks.append(_probe("node>=18", lambda: (
        "PASS" if node else "FAIL",
        (subprocess.run([node, "--version"], capture_output=True, text=True).stdout.strip()
         if node else "未找到 node（用 scripts/sim.sh 会尝试 DSH/Electron/nvm 兜底）"))))
    if node:
        def engine():
            r = subprocess.run([node, "--input-type=module", "-e",
                                "import {Match} from './src/match.js'; new Match(); console.log('ok')"],
                               cwd=ROOT / "Nuwa-R1", capture_output=True, text=True, timeout=30)
            if r.returncode:
                return "FAIL", (r.stderr or r.stdout)[-300:]
            return "PASS", "Match 引擎可导入"
        checks.append(_probe("js_engine", engine))
    nm = ROOT / "Nuwa-R1/node_modules"
    checks.append(_probe("node_modules", lambda: ("PASS" if nm.is_dir() else "BLOCKED",
                                                  str(nm) if nm.is_dir() else "未安装（scripts/sim.sh build）")))
    test_files = list((ROOT / "Nuwa-R1/tests").glob("*.test.mjs"))
    checks.append(_probe("js_test_files", lambda: ("PASS" if test_files else "FAIL", f"{len(test_files)} 个测试文件")))
    return checks


def check_physics():
    checks = []
    for mod in ("numpy", "mujoco", "yaml"):
        checks.append(_probe(f"python:{mod}", lambda m=mod: (
            "PASS", getattr(importlib.import_module(m), "__version__", "ok"))))

    def protocol():
        from physim.paths import ensure_meic_livo
        ensure_meic_livo()
        import meic_livo.protocol as p
        path = Path(p.__file__).resolve()
        ok = path.is_relative_to(ROOT / "meic_livo")
        return ("PASS" if ok else "FAIL"), f"{path}"
    checks.append(_probe("meic_livo_protocol", protocol))

    def fourwheel():
        from physim.full_field import scene
        import mujoco as mj
        m = mj.MjModel.from_xml_string(scene())
        return "PASS", f"nbody={m.nbody} nq={m.nq} nu={m.nu}"
    checks.append(_probe("fourwheel_scene", fourwheel))

    def loop():
        from physim.integrated_loop import run_integrated  # noqa: F401
        return "PASS", "integrated_loop 可导入"
    checks.append(_probe("integrated_loop", loop))

    def go2():
        try:
            from physim.engine import PhysicalEngine
            PhysicalEngine()
            return "PASS", "nuwa_robotics 完整资产可用"
        except Exception as exc:  # noqa: BLE001
            return _missing(f"nuwa_robotics Go2 完整资产不可用: {type(exc).__name__}: {str(exc)[-200:]}")
    checks.append(_probe("full_go2_field", go2))
    return checks


def check_vision():
    checks = []
    for mod in ("cv2", "torch", "ultralytics"):
        checks.append(_optional_module(mod))

    def weights():
        try:
            from vision.r9_inference import R9_DIR, DETECT_MODEL, SEG_MODEL, POSE_MODEL
        except ModuleNotFoundError as exc:
            return "BLOCKED", f"先装视觉依赖: {exc}"
        missing = [str(p) for p in (DETECT_MODEL, SEG_MODEL, POSE_MODEL) if not Path(p).is_file()]
        if missing:
            return _missing(f"R9 权重缺失 ({R9_DIR}); 设 MEIC_R9_DIR")
        return "PASS", str(R9_DIR)
    checks.append(_probe("r9_weights", weights))
    return checks


def check_ros():
    checks = []
    checks.append(_probe("ros2_cli", lambda: ("PASS" if shutil.which("ros2") else "BLOCKED",
                                               shutil.which("ros2") or "未找到 ros2（需要 Ubuntu 22.04 + ROS 2 Humble）")))
    checks.append(_optional_module("rclpy"))

    def bridge():
        p = ROOT / "nuwa_robotics/ros2/nuwa_gazebo/scripts/mujoco_ros_bridge.py"
        return ("PASS" if p.is_file() else "FAIL"), str(p)
    checks.append(_probe("bridge_source", bridge))
    checks.append(_probe("fastlivo_config", lambda: ("PASS" if (ROOT / "fastlivo/config").is_dir() else "FAIL",
                                                     str(ROOT / "fastlivo/config"))))
    return checks


CATEGORIES = {"logic": check_logic, "physics": check_physics, "vision": check_vision, "ros": check_ros}


def overall(checks):
    if any(c["status"] == "FAIL" for c in checks):
        return "FAIL"
    if any(c["status"] == "BLOCKED" for c in checks):
        return "BLOCKED"
    return "PASS"


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--only", help="逗号分隔: logic,physics,vision,ros")
    ap.add_argument("--allow-blocked", action="store_true")
    args = ap.parse_args(argv)
    names = [n.strip() for n in args.only.split(",")] if args.only else list(CATEGORIES)
    out = {}
    for name in names:
        if name not in CATEGORIES:
            raise SystemExit(f"未知类别 {name}")
        checks = CATEGORIES[name]()
        out[name] = {"status": overall(checks), "checks": checks}
        if not args.json:
            print(f"== {name}: {out[name]['status']} ==")
            for c in checks:
                print(f"  {c['status']:7} {c['name']:24} {c['detail']}")
    if args.json:
        print(json.dumps(out, ensure_ascii=False))
    statuses = [v["status"] for v in out.values()]
    if "FAIL" in statuses:
        return 1
    if "BLOCKED" in statuses and not args.allow_blocked:
        return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
