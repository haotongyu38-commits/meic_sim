#!/usr/bin/env bash
# 一键验证 meic_sim 全链路：逻辑层 + 物理 + 视觉 + 定位 + 串口 + meic_livo 导航/决策。
set -o pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
export PYTHONPATH="/data/workspace/meic_livo/ros/meic_livo:$PYTHONPATH"
export PATH="$HOME/.nvm/versions/node/v22.23.4/bin:$PATH"
cd "$ROOT"

echo "===== 1/5 逻辑层（JS 残局/保存/对比 + Python 策略）====="
"$HERE/sim.sh" test 2>&1 | grep -E "# pass|# fail|OK|Ran" | head -4

echo "===== 2/5 物理：引擎 + MEIC v2 串口 + 闭环驱动 ====="
python3 -m unittest physim.tests.test_engine physim.tests.test_mcu physim.tests.test_closed_loop physim.tests.test_full_field physim.tests.test_integrated 2>&1 | tail -3

echo "===== 3/5 视觉（R9 三模型）====="
python3 -m unittest vision.test_vision 2>&1 | tail -3

echo "===== 4/5 雷达定位（KISS-ICP）====="
python3 -m unittest localization.kiss_icp_test 2>&1 | tail -3

echo "===== 5/5 meic_livo 自身（串口互验 + 决策 + 坡道 15 例 + 阶梯 27 例）====="
cd /data/workspace/meic_livo
python3 -m unittest tests.test_wire_c tests.test_core tests.test_ramp tests.test_routes 2>&1 | tail -2
python3 sim/mission_sim.py 2>&1 | tail -1
python3 sim/ramp_mujoco.py --jobs 4 2>&1 | tail -1
python3 sim/stairs_sim.py 2>&1 | tail -1
echo "===== 全部完成 ====="
