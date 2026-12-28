#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在 MuJoCo + D455 相机闭环里直接测你的 Python 上位机策略。

把文件放到 upper_code/ 或任意路径（class Policy / create_policy() / decide(obs)），然后：
    .venv/bin/python scripts/test_camera_policy.py --file upper_code/example_policy.py
也可 --policy maxprofit_py 使用 br_policy/policies/ 自动发现的策略。
流程：D455 RGB-D 感知 → 你的 decide(obs) → 四舵轮自主接近 → 腕翻 → 回拍复检 → V4 计分。
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def _load_file(path: Path):
    spec = importlib.util.spec_from_file_location("upper_policy_dropin", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    if hasattr(mod, "create_policy"):
        obj = mod.create_policy()
    elif hasattr(mod, "Policy"):
        obj = mod.Policy()
    elif hasattr(mod, "decide"):
        return mod.decide
    else:
        raise SystemExit("file must define class Policy, create_policy(), or decide(obs)")
    if hasattr(obj, "reset"):
        obj.reset({"side": "red", "remaining_s": 60.0, "rules_profile": "match"})
    return obj.decide


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--file", type=Path, help="your policy .py file")
    g.add_argument("--policy", help="auto-discovered br_policy name (e.g. maxprofit_py)")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()
    if args.file:
        fn = _load_file(args.file.expanduser().resolve())
        name = args.file.stem
    else:
        sys.path.insert(0, str(ROOT / "br_policy"))
        from policy import create_policy
        obj = create_policy(args.policy)
        obj.reset({"side": "red", "remaining_s": 60.0, "rules_profile": "match"})
        fn = obj.decide
        name = args.policy
    from physim.grasp_place import run_camera_flip
    r = run_camera_flip(policy_fn=fn)
    out = {"policy": name, "action": r["action"],
           "camera_before": r["before_layers"], "camera_after": r["after_layers"],
           "drive_to": r["drive_to"], "drive_back": r["drive_back"],
           "v4_delta": r["v4_delta"]}
    print(json.dumps(out, ensure_ascii=False, indent=2))
    out_dir = ROOT / "artifacts" / f"camera-code-{name}"
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "result.json").write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n")
    return 0 if (r["action"].get("intent") == "flip" and r["v4_delta"] == {"red": 40, "blue": -40}) else 1


if __name__ == "__main__":
    raise SystemExit(main())
