#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P05 持续运行整局的 Python 策略进程（JSON Lines）。

协议（stdin/stdout 各一行一个 JSON）：
  host -> {"type":"reset","id":1,"context":{...}}
  host -> {"type":"decide","id":2,"observation":{...}}
  proc -> {"type":"ready","policy":"baseline","version":"..."}
  proc -> {"type":"result","id":2,"ok":true,"action":{...},"inference_ms":1.2}
  proc -> {"type":"result","id":2,"ok":false,"error":"ValueError: ..."}

stdout 只保留协议行；策略自己的 print 被重定向到 stderr。策略实例在 reset 间保持，
同一实例跨整局 decide 调用（不是逐帧新建/逐帧 reset）。
"""
from __future__ import annotations

import argparse
import contextlib
import hashlib
import io
import json
import sys
import time
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from policy import POLICIES, create_policy  # noqa: E402


def module_version(name: str) -> str:
    h = hashlib.sha256()
    for f in sorted(HERE.glob("*.py")) + sorted((HERE / "policies").glob("*.py")):
        h.update(f.name.encode())
        h.update(f.read_bytes())
    return f"{name}@{h.hexdigest()[:12]}"


def send(obj):
    sys.stdout.write(json.dumps(obj, ensure_ascii=False) + "\n")
    sys.stdout.flush()


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default="baseline")
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args(argv)
    if args.list:
        print(json.dumps([{"name": k, "version": module_version(k)} for k in sorted(POLICIES)]))
        return 0
    if args.policy not in POLICIES:
        send({"type": "error", "error": f"unknown policy: {args.policy}"})
        return 2
    policy = create_policy(args.policy)
    send({"type": "ready", "policy": args.policy, "version": module_version(args.policy)})
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        try:
            req = json.loads(line)
        except json.JSONDecodeError as exc:
            send({"type": "error", "error": f"bad_json: {exc}"})
            continue
        typ = req.get("type")
        rid = req.get("id")
        if typ == "shutdown":
            break
        if typ == "reset":
            try:
                with contextlib.redirect_stdout(sys.stderr):
                    policy.reset(req.get("context") or {})
                send({"type": "result", "id": rid, "ok": True})
            except Exception as exc:  # noqa: BLE001
                send({"type": "result", "id": rid, "ok": False,
                      "error": f"{type(exc).__name__}: {exc}"})
            continue
        if typ == "decide":
            buf = io.StringIO()
            t0 = time.perf_counter()
            try:
                with contextlib.redirect_stdout(buf):
                    action = policy.decide(req.get("observation"))
                ms = (time.perf_counter() - t0) * 1000.0
                send({"type": "result", "id": rid, "ok": True, "action": action,
                      "inference_ms": round(ms, 3)})
            except Exception as exc:  # noqa: BLE001
                ms = (time.perf_counter() - t0) * 1000.0
                send({"type": "result", "id": rid, "ok": False,
                      "error": f"{type(exc).__name__}: {exc}", "inference_ms": round(ms, 3),
                      "traceback": traceback.format_exc()[-800:]})
            if buf.getvalue():
                sys.stderr.write(buf.getvalue())
            sys.stderr.flush()
            continue
        send({"type": "error", "error": f"unknown request type: {typ}"})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
