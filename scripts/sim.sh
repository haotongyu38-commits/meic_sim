#!/usr/bin/env bash
# 女娲补天 BR 仿真平台 · 一键脚本
# 用法见 README.md。所有命令都在 Nuwa-R1 目录内执行，并确保使用 Node 22+。
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
APP="$ROOT/Nuwa-R1"
CLI="$APP/cli/sim.mjs"

# —— 定位 Node 22+（优先 nvm，其次系统 node）-----------------------------
export PATH="$HOME/.nvm/versions/node/v22.23.4/bin:$PATH"
if ! command -v node >/dev/null 2>&1; then
  echo "[sim.sh] 未找到 node，请安装 Node.js 22+（推荐 nvm）" >&2
  exit 1
fi
NODE_MAJOR="$(node -p 'process.versions.node.split(".")[0]')"
if [ "$NODE_MAJOR" -lt 18 ]; then
  echo "[sim.sh] 需要 Node 18+，当前 $(node -v)。已尝试 ~/.nvm/versions/node/v22.23.4。" >&2
  exit 1
fi

doctor() {
  echo "== doctor =="
  echo "node:  $(node -v)"
  echo "npm:   $(npm -v 2>/dev/null || echo '缺失')"
  echo "python: $(python3 --version 2>/dev/null || echo '缺失')"
  [ -d "$APP/node_modules" ] && echo "依赖: 已安装" || echo "依赖: 未安装（先运行 scripts/sim.sh build）"
  node "$CLI" doctor
}

build() {
  cd "$APP"
  npm install --no-audit --no-fund
  npm run build
  echo "[sim.sh] 构建完成：$APP/dist 与 $APP/Nuwa-R1.html"
}

test() {
  cd "$APP"
  echo "== JS 引擎与逻辑测试 =="
  node --test tests/*.test.mjs
  echo "== Python 策略测试 =="
  (cd "$ROOT/br_policy" && python3 -m unittest discover -s tests -p 'test_*.py' 2>/dev/null || python3 test_policy.py)
  echo "[sim.sh] 全部测试通过"
}

run() {
  cd "$APP"
  if [ "${1:-gui}" = "headless" ]; then
    echo "[sim.sh] headless 模式：仅验证引擎可启动（不做浏览器渲染）。"
    node --input-type=module -e 'import {Match} from "./src/match.js"; new Match(); console.log("引擎启动 OK")'
    return
  fi
  if [ ! -d "$APP/node_modules" ]; then echo "先运行 scripts/sim.sh build" >&2; exit 1; fi
  echo "[sim.sh] 启动开发服务器 → http://127.0.0.1:5173/ （浏览器打开）"
  exec npm run dev
}

# 逻辑命令直接委托给 CLI
logic() {
  node "$CLI" "$@"
}

cmd="${1:-doctor}"
shift || true
case "$cmd" in
  doctor) doctor ;;
  build) build ;;
  run) run "$@" ;;
  test) test ;;
  endgame|retry|fork|benchmark) logic "$cmd" "$@" ;;
  *)
    echo "用法: scripts/sim.sh <doctor|build|run|test|endgame|retry|fork|benchmark> [参数]" >&2
    echo "示例:" >&2
    echo "  scripts/sim.sh doctor" >&2
    echo "  scripts/sim.sh build" >&2
    echo "  scripts/sim.sh run            # 打开浏览器可视化" >&2
    echo "  scripts/sim.sh test" >&2
    echo "  scripts/sim.sh endgame --seed 42 --remaining 25 --side red --difficulty hard" >&2
    echo "  scripts/sim.sh retry --case <目录> --algo baseline" >&2
    echo "  scripts/sim.sh fork --case <目录> --lock br,cargo,time --count 8" >&2
    echo "  scripts/sim.sh benchmark --seeds 10 --algo baseline --algo2 greedy" >&2
    exit 1
    ;;
esac
