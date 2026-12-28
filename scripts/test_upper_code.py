#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Drop-in upper-computer (BR high-level policy) test runner.

Put your policy file in br_policy/policies/*.py (auto-discovered, see its README /
example_aggressive.py / maxprofit_policy.py), then run:
    .venv/bin/python scripts/test_upper_code.py --policy my_policy --seeds 20
It runs the Python policy in the Nuwa-R1 V4 match logic over random endgames
(real scoring rules; observations are camera-model visible/remembered/unknown)
and compares it with baseline/greedy.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PY = ROOT / ".venv/bin/python"
NODE = Path("/Applications/DeepSeek Harness.app/Contents/Resources/runtime/primary-runtime/dependencies/node/bin/node")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default="maxprofit_py", help="name auto-discovered from br_policy/policies/")
    ap.add_argument("--vs", default="baseline", help="baseline | greedy | maxprofit | py:<name>")
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--remaining", type=int, default=25)
    ap.add_argument("--side", default="red", choices=["red", "blue"])
    ap.add_argument("--run-id", default="upper-code")
    args = ap.parse_args()
    # 1) confirm the policy auto-discovers
    env = dict(os.environ)
    env["PATH"] = str(NODE.parent) + os.pathsep + env.get("PATH", "")
    r = subprocess.run([str(PY), str(ROOT / "br_policy/policy_server.py"), "--list"],
                       capture_output=True, text=True, env=env)
    if r.returncode != 0:
        print(r.stderr or r.stdout); return 2
    if not any(x.get("name") == args.policy for x in json.loads(r.stdout)):
        print(f"policy {args.policy!r} not found. Put a BasePolicy subclass in br_policy/policies/*.py "
              f"(auto-discovered; see example_aggressive.py).", file=sys.stderr)
        return 2
    # 2) run the real match-logic benchmark via the existing Python-policy bridge
    out = ROOT / "artifacts" / f"upper-code-{args.run_id}"
    cmd = [str(NODE), str(ROOT / "Nuwa-R1/cli/sim.mjs"), "benchmark",
           "--seeds", str(args.seeds), "--remaining", str(args.remaining),
           "--side", args.side, "--algo", f"py:{args.policy}", "--algo2", args.vs,
           "--run-id", f"upper-code-{args.run_id}", "--out", str(out), "--timeout-ms", "1500"]
    r = subprocess.run(cmd, cwd=str(ROOT / "Nuwa-R1"), capture_output=True, text=True, env=env, timeout=900)
    if r.returncode != 0:
        print(r.stderr[-2000:]); print(r.stdout[-2000:]); return r.returncode
    try:
        res = json.loads(r.stdout)
    except Exception:
        print(r.stdout[-3000:]); return 1
    stats = res["stats"]
    summary = {"policy": args.policy, "vs": args.vs, "seeds": args.seeds, "remaining": args.remaining,
               "side": args.side, "run_dir": str(out), "stats": stats}
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    (out / "upper_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
