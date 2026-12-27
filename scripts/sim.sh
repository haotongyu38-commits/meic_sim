#!/usr/bin/env bash
# 女娲补天 BR 仿真平台 · 一键脚本
# 用法见 README.md。所有命令按脚本相对路径定位，不依赖 ~/.nvm 或 /data/workspace。
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib.sh
source "$HERE/lib.sh"
trap meic_cleanup_node EXIT
ROOT="$(meic_root)"
APP="$ROOT/Nuwa-R1"
CLI="$APP/cli/sim.mjs"
PY="$(meic_python)"
meic_setup_node
meic_setup_livo

doctor() {
  "$PY" "$ROOT/scripts/doctor.py" "$@"
}

build() {
  cd "$APP"
  if [ ! -d node_modules ]; then
    if command -v npm >/dev/null 2>&1; then
      npm install --no-audit --no-fund
    elif command -v pnpm >/dev/null 2>&1; then
      pnpm install
    elif [ -f "$(dirname "$MEIC_NODE")/../primary-runtime/dependencies/pnpm/bin/pnpm.cjs" ]; then
      node "$(dirname "$MEIC_NODE")/../primary-runtime/dependencies/pnpm/bin/pnpm.cjs" install
    else
      echo "[sim.sh] 需要 npm/pnpm 安装 Nuwa-R1 依赖（或把 node_modules 放到 $APP/node_modules）" >&2
      exit 1
    fi
  fi
  node node_modules/vite/bin/vite.js build
  node build-offline.mjs
  echo "[sim.sh] 构建完成：$APP/dist 与 $APP/Nuwa-R1.html"
}

test() {
  cd "$APP"
  echo "== JS 引擎与逻辑测试 =="
  node --test tests/*.test.mjs
  echo "== Python 策略测试 =="
  (cd "$ROOT/br_policy" && "$PY" test_policy.py)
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
  exec node node_modules/vite/bin/vite.js --host 127.0.0.1
}

logic() {
  node "$CLI" "$@"
}

cmd="${1:-doctor}"
shift || true
case "$cmd" in
  doctor) doctor "$@" ;;
  build) build ;;
  run) run "$@" ;;
  test) test ;;
  endgame|retry|fork|benchmark) logic "$cmd" "$@" ;;
  verify) exec "$ROOT/scripts/verify_all.sh" "$@" ;;
  audit) exec "$PY" "$ROOT/tools/meic_sim_audit.py" "$ROOT" "$@" ;;
  *)
    echo "用法: scripts/sim.sh <doctor|build|run|test|verify|audit|endgame|retry|fork|benchmark> [参数]" >&2
    echo "示例:" >&2
    echo "  scripts/sim.sh doctor" >&2
    echo "  scripts/sim.sh build" >&2
    echo "  scripts/sim.sh run            # 打开浏览器可视化" >&2
    echo "  scripts/sim.sh test" >&2
    echo "  scripts/sim.sh verify         # 一键验收（真实退出码）" >&2
    echo "  scripts/sim.sh audit --seeds 100 --no-physics" >&2
    echo "  scripts/sim.sh endgame --seed 42 --remaining 25 --side red --difficulty hard" >&2
    echo "  scripts/sim.sh retry --case <目录> --algo baseline" >&2
    echo "  scripts/sim.sh fork --case <目录> --lock br,cargo,time --count 8" >&2
    echo "  scripts/sim.sh benchmark --seeds 10 --algo baseline --algo2 greedy" >&2
    exit 1
    ;;
esac
