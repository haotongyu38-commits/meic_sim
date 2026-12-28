#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""meic_sim 一键验收（P01 重写）。

- 逐条收集真实退出码，不 tail/grep 掉失败；完整日志写 artifacts/<run_id>/。
- 未安装依赖 / 缺资产 / ROS 不可用的组明确标 BLOCKED，不打印“全部完成”。
- 零测试（发现 0 项）判 FAIL。
- 默认必测组 logic,physics；其余组若可运行则运行，缺依赖标 BLOCKED。
退出码：0 所有必测 PASS 且没有 FAIL；1 任一 FAIL；2 必有 BLOCKED（或 --strict 下任意 BLOCKED）。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PY = os.environ.get("MEIC_PYTHON") or sys.executable
NODE = shutil.which("node") or os.environ.get("MEIC_NODE") or "node"

STATE = {"node": NODE, "py": PY}


def _clean_env(extra=None):
    env = os.environ.copy()
    for k, v in (extra or {}).items():
        env[k] = v
    # 只允许仓库内置 meic_livo（除非用户显式 MEIC_LIVO_ROOT）
    env.setdefault("MEIC_LIVO_ROOT", str(ROOT / "meic_livo"))
    env.setdefault("MEIC_PYTHON", PY)
    return env


def _python_code(code, cwd=ROOT, env=None, timeout=120):
    return subprocess.run([PY, "-c", code], cwd=str(cwd), env=_clean_env(env),
                          capture_output=True, text=True, timeout=timeout)


def _has_python(code):
    try:
        return _python_code(code).returncode == 0
    except Exception:  # noqa: BLE001
        return False


def _groups():
    livo = Path(os.environ.get("MEIC_LIVO_ROOT", ROOT / "meic_livo"))
    livo_env = {"PYTHONPATH": f"{livo / 'ros/meic_livo'}:{livo / 'sim'}"}
    return [
        {
            "name": "logic", "required": True,
            "commands": [
                {"label": "js_tests", "cmd": [NODE, "--test"] + sorted(str(p) for p in (ROOT / "Nuwa-R1/tests").glob("*.test.mjs")),
                 "cwd": ROOT / "Nuwa-R1", "min_tests_re": r"ℹ tests (\d+)", "min_tests": 1},
                {"label": "python_policy", "cmd": [PY, str(ROOT / "br_policy/test_policy.py")],
                 "cwd": ROOT / "br_policy", "min_tests_re": r"Ran (\d+) test", "min_tests": 1},
            ],
        },
        {
            "name": "physics", "required": True,
            "commands": [
                {"label": "mcu_loop_fourwheel",
                 "cmd": [PY, "-m", "unittest", "physim.tests.test_mcu", "physim.tests.test_closed_loop",
                         "physim.tests.test_full_field", "physim.tests.test_integrated",
                         "physim.tests.test_field_consistency", "physim.tests.test_robot_profile",
                         "physim.tests.test_sensor_clock", "localization.test_metrics",
                         "physim.tests.test_urdf_model", "physim.tests.test_sensor_extrinsics",
                         "physim.tests.test_competition_scene", "physim.tests.test_competition_planners",
                         "physim.tests.test_competition_mechanisms", "physim.tests.test_competition_props",
                         "physim.tests.test_route_decision",
                         "physim.tests.test_competition_grasp", "physim.tests.test_v4_score",
                         "physim.tests.test_camera_perception", "physim.tests.test_pb2025_nav",
                         "physim.tests.test_nvwa_b132_bridge", "physim.tests.test_repair_evidence", "physim.tests.test_br_stream", "physim.tests.test_tools", "physim.tests.test_br_display"],
                 "cwd": ROOT, "min_tests_re": r"Ran (\d+) test", "min_tests": 5},
            ],
        },
        {
            "name": "stair_gear", "required": False,
            "commands": [{"label": "urdf_carriage_contact",
                          "cmd": [PY, "-m", "unittest", "physim.tests.test_stair_gear"],
                          "cwd": ROOT, "min_tests_re": r"Ran (\d+) test", "min_tests": 5}],
        },
        {
            "name": "stairs_contact", "required": False,
            "commands": [{"label": "four_wheel_load_gate",
                          "cmd": [PY, "scripts/run_mechanism_evidence.py", "--require-stairs"],
                          "cwd": ROOT}],
        },
        {
            "name": "meic_livo", "required": False,
            "commands": [
                {"label": "livo_protocol_routes_tests",
                 "cmd": [PY, "-m", "unittest", "tests.test_wire_c", "tests.test_core",
                         "tests.test_ramp", "tests.test_routes"],
                 "cwd": livo, "env": livo_env, "min_tests_re": r"Ran (\d+) test", "min_tests": 20},
            ],
            "blocked_if_log": ["PermissionError: [Errno 1] Operation not permitted"],
        },
        {
            "name": "meic_livo_sim", "required": False,
            "commands": [
                {"label": "mission_sim", "cmd": [PY, "sim/mission_sim.py"], "cwd": livo, "env": livo_env},
                {"label": "ramp_mujoco_fixed", "cmd": [PY, "sim/ramp_mujoco.py", "--trials", "0"],
                 "cwd": livo, "env": livo_env},
                {"label": "stairs_sim", "cmd": [PY, "sim/stairs_sim.py"], "cwd": livo, "env": livo_env},
            ],
        },
        {
            "name": "vision", "required": False,
            "available": lambda: _has_python(
                "import torch, ultralytics, cv2; from pathlib import Path; "
                "from vision.r9_inference import DETECT_MODEL, SEG_MODEL, POSE_MODEL; "
                "assert all(Path(p).is_file() for p in (DETECT_MODEL, SEG_MODEL, POSE_MODEL))"),
            "blocked_reason": "缺 torch/ultralytics 或 R9 权重（设置 MEIC_R9_DIR）",
            "commands": [{"label": "r9_on_sim_camera", "cmd": [PY, "-m", "unittest", "vision.test_vision"],
                          "cwd": ROOT, "min_tests_re": r"Ran (\d+) test", "min_tests": 1}],
        },
        {
            "name": "localization", "required": False,
            "available": lambda: _has_python("import kiss_icp"),
            "blocked_reason": "缺 kiss_icp；BR 定位测试待接新四舵轮 engine",
            "commands": [{"label": "kiss_icp", "cmd": [PY, "-m", "unittest", "localization.kiss_icp_test"],
                          "cwd": ROOT, "min_tests_re": r"Ran (\d+) test", "min_tests": 1}],
        },
        {
            "name": "ui_offline", "required": False,
            "available": lambda: (shutil.which("node") is not None and
                                  (Path("/Applications/Google Chrome.app").exists()
                                   or bool(shutil.which("google-chrome"))
                                   or bool(shutil.which("chromium"))) and
                                  (ROOT / "Nuwa-R1/node_modules/playwright-core").is_dir()
                                  and (ROOT / "Nuwa-R1/Nuwa-R1.html").is_file()),
            "blocked_reason": "缺 Chrome/playwright-core 或尚未 build Nuwa-R1.html",
            "commands": [{"label": "browser_offline_smoke",
                          "cmd": [NODE, "tests/browser.mjs", "--offline"],
                          "cwd": ROOT / "Nuwa-R1", "env": {"NUWA_BROWSER": "chrome"}}],
        },
        {
            "name": "ros", "required": False,
            "available": lambda: bool(shutil.which("ros2")),
            "blocked_reason": "未安装 ROS 2 Humble 或未 source 工作区（本机导出 BLOCKED，不冒充实测）",
            "commands": [],
        },
    ]


def _run_cmd(spec):
    cmd = spec["cmd"]
    cwd = str(spec.get("cwd", ROOT))
    env = _clean_env(spec.get("env"))
    t0 = time.time()
    try:
        proc = subprocess.run(cmd, cwd=cwd, env=env, capture_output=True, text=True, timeout=spec.get("timeout", 3600))
        out = (proc.stdout or "") + ("\n[stderr]\n" + proc.stderr if proc.stderr else "")
        rc = proc.returncode
    except subprocess.TimeoutExpired as exc:
        out = f"TIMEOUT after {exc.timeout}s\n" + ((exc.stdout or "") if isinstance(exc.stdout, str) else "")
        rc = 124
    except Exception as exc:  # noqa: BLE001
        out = f"spawn error: {type(exc).__name__}: {exc}"
        rc = 127
    count = None
    rex = spec.get("min_tests_re")
    if rex:
        m = re.findall(rex, out)
        count = int(m[-1]) if m else 0
    status = "PASS" if rc == 0 else "FAIL"
    if rc == 0 and spec.get("min_tests") and (count or 0) < spec["min_tests"]:
        status = "FAIL"
    return {"label": spec["label"], "cmd": cmd, "cwd": cwd, "returncode": rc, "status": status,
            "tests": count, "seconds": round(time.time() - t0, 2), "output": out}


def _git(*args):
    try:
        return subprocess.run(["git"] + list(args), cwd=str(ROOT), capture_output=True, text=True).stdout.strip()
    except Exception:  # noqa: BLE001
        return ""


def _sha256(path):
    try:
        h = hashlib.sha256()
        with open(path, "rb") as f:
            for chunk in iter(lambda: f.read(65536), b""):
                h.update(chunk)
        return h.hexdigest()
    except OSError:
        return None


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-id", default=None)
    ap.add_argument("--groups", default=None, help="逗号分隔；默认运行所有组")
    ap.add_argument("--required", help="逗号分隔的必测组，默认检查所选组中的 logic、physics")
    ap.add_argument("--strict", action="store_true", help="任何 BLOCKED 也返回非零")
    ap.add_argument("--json-out", default=None)
    args = ap.parse_args(argv)

    groups = _groups()
    known = {g["name"] for g in groups}
    selected = {g.strip() for g in args.groups.split(",") if g.strip()} if args.groups is not None else known
    required = ({g.strip() for g in args.required.split(",") if g.strip()}
                if args.required is not None else {"logic", "physics"} & selected)
    if not selected or selected - known:
        ap.error(f"未知或空的验收组：{args.groups}（可选 {', '.join(sorted(known))}）")
    if required - selected:
        ap.error(f"必测组未被选中：{', '.join(sorted(required - selected))}")

    run_id = args.run_id or time.strftime("verify-%Y%m%d-%H%M%S")
    outdir = ROOT / "artifacts" / run_id
    outdir.mkdir(parents=True, exist_ok=True)
    started = time.strftime("%Y-%m-%dT%H:%M:%S%z")
    t0 = time.time()
    results = []
    for g in groups:
        name = g["name"]
        if name not in selected:
            continue
        if "available" in g:
            try:
                ok = bool(g["available"]())
            except Exception:  # noqa: BLE001
                ok = False
            if not ok:
                results.append({"name": name, "status": "BLOCKED", "required": name in required,
                                "reason": g.get("blocked_reason", "依赖不可用"), "commands": []})
                (outdir / f"{name}.log").write_text(g.get("blocked_reason", "blocked") + "\n")
                continue
        if not g.get("commands"):
            # 例如 ros：即使检测到命令，也没有本机可执行的实车/ROS 验收
            results.append({"name": name, "status": "BLOCKED", "required": name in required,
                            "reason": g.get("blocked_reason", "本机无法运行此组"), "commands": []})
            (outdir / f"{name}.log").write_text(g.get("blocked_reason", "blocked") + "\n")
            continue
        cmd_results = []
        for spec in g["commands"]:
            spec = dict(spec)
            spec.setdefault("timeout", 3600)
            r = _run_cmd(spec)
            (outdir / f"{name}-{r['label']}.log").write_text(r.pop("output") + "\n")
            cmd_results.append(r)
        fail = [r for r in cmd_results if r["status"] != "PASS"]
        blocked_log = any(any(t in (outdir / f"{name}-{r['label']}.log").read_text(errors="ignore")
                              for t in g.get("blocked_if_log", [])) for r in fail)
        if fail and blocked_log:
            status = "BLOCKED"
            reason = "环境权限限制：PTY 创建被拒（非代码断言失败）"
        elif fail:
            status = "FAIL"
            reason = "; ".join(f"{r['label']} rc={r['returncode']}" for r in fail)
        else:
            status = "PASS"
            reason = ""
        results.append({"name": name, "status": status, "required": name in required,
                        "reason": reason, "commands": cmd_results})

    # 结果汇总
    counts = {s: sum(1 for r in results if r["status"] == s) for s in ("PASS", "FAIL", "BLOCKED", "SKIPPED")}
    any_fail = counts["FAIL"] > 0
    req_bad = [r["name"] for r in results if r["required"] and r["status"] != "PASS"]
    print("\n================ meic_sim verify_all ================")
    for r in results:
        tests = sum(c.get("tests") or 0 for c in r["commands"])
        print(f"[{r['status']:7}] {r['name']:16} required={str(r['required']):5} tests={tests:3} {r['reason']}")
        for c in r["commands"]:
            print(f"            {c['status']:4} rc={c['returncode']:3} tests={c.get('tests')} {c['label']} ({c['seconds']}s)")
    print(f"Summary: PASS={counts['PASS']} FAIL={counts['FAIL']} BLOCKED={counts['BLOCKED']} SKIPPED={counts['SKIPPED']}")
    print(f"run_id={run_id} artifacts={outdir}")

    manifest = {
        "run_id": run_id, "started_at": started, "duration_s": round(time.time() - t0, 2),
        "command": " ".join([sys.executable, "scripts/verify_all.py"] + (argv or sys.argv[1:])),
        "cwd": str(ROOT), "python": sys.version, "python_executable": PY,
        "node": NODE, "platform": platform.platform(), "required": sorted(required),
        "git_commit": _git("rev-parse", "HEAD"), "git_branch": _git("rev-parse", "--abbrev-ref", "HEAD"),
        "git_status_short": _git("status", "--short"), "groups": results,
        "counts": counts, "exit_required_bad": req_bad, "strict": bool(args.strict),
        "resolved": {"MEIC_LIVO_ROOT": os.environ.get("MEIC_LIVO_ROOT", str(ROOT / "meic_livo"))},
        "config_fingerprints": {
            "ramp.example.yaml": _sha256(ROOT / "meic_livo/ros/meic_livo/config/ramp.example.yaml"),
            "package.json": _sha256(ROOT / "Nuwa-R1/package.json"),
            "full_field.py": _sha256(ROOT / "physim/full_field.py"),
            "mcu.py": _sha256(ROOT / "physim/mcu.py"),
            "integrated_loop.py": _sha256(ROOT / "physim/integrated_loop.py"),
            "perception.js": _sha256(ROOT / "Nuwa-R1/src/perception.js"),
        },
    }
    (outdir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
    (outdir / "replay.json").write_text(json.dumps({
        r["name"]: [{"cmd": c["cmd"], "cwd": c["cwd"]} for c in r["commands"]]
        for r in results if r["status"] in ("FAIL", "BLOCKED")
    }, ensure_ascii=False, indent=2))
    (outdir / "test_results.json").write_text(json.dumps(results, ensure_ascii=False, indent=2))

    if args.json_out:
        Path(args.json_out).write_text(json.dumps(manifest, ensure_ascii=False, indent=2))

    if any_fail:
        code = 1
    elif req_bad:
        code = 2
    elif args.strict and counts["BLOCKED"]:
        code = 2
    else:
        code = 0
    print("verdict:", "FAIL" if code == 1 else ("REQUIRED/BLOCKED" if code == 2 else "PASS"))
    return code


if __name__ == "__main__":
    raise SystemExit(main())
