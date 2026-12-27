#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把一份观测 JSON 喂给策略，输出一份决策 JSON。

用法（单题）：
    python3 run_observation.py --policy baseline --obs obs.json --side red
    echo '{"cargo":[],"towers":[...],...}' | python3 run_observation.py --policy greedy --side red

输出：
    {"intent":"build","towerId":3,"confidence":0.8,"reason":"..."}

这是与 ROS 2 节点对接的适配器雏形：你的上位机把传感器/定位拼成 observation，
调用这里的 decide 得到高层动作，再交给低层执行。
"""
import argparse
import json
import sys

from policy import create_policy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", default="baseline", help="baseline|greedy|random|mlp_placeholder")
    ap.add_argument("--obs", help="observation JSON 文件路径（缺省读 stdin）")
    ap.add_argument("--side", default="red")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    if args.obs:
        with open(args.obs, "r", encoding="utf-8") as f:
            obs = json.load(f)
    else:
        obs = json.load(sys.stdin)

    policy = create_policy(args.policy, seed=args.seed)
    policy.reset({"side": args.side, "remaining_s": obs.get("remaining_s", 180.0),
                  "rules_profile": "match", "seed": args.seed})
    decision = policy.decide(obs)
    json.dump(decision, sys.stdout, ensure_ascii=False)
    sys.stdout.write("\n")


if __name__ == "__main__":
    main()
