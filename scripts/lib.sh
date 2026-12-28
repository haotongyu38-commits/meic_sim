#!/usr/bin/env bash
# meic_sim 共用 shell 辅助函数：只依赖脚本相对路径，不写死 ~/.nvm 或 /data/workspace。
# shellcheck shell=bash

meic_root() {
  local here
  here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  (cd "$here/.." && pwd)
}

meic_find_node() {
  local c
  if [ -n "${MEIC_NODE:-}" ] && [ -x "$MEIC_NODE" ]; then echo "$MEIC_NODE"; return 0; fi
  c="$(command -v node 2>/dev/null || true)"
  if [ -n "$c" ] && [ -x "$c" ]; then echo "$c"; return 0; fi
  # Prefer a real node binary over the GUI executable: using the DSH Electron
  # binary as node works but is extremely slow for `node --test` runs.
  for c in \
    "/Applications/DeepSeek Harness.app/Contents/Resources/runtime/primary-runtime/dependencies/node/bin/node" \
    "$HOME"/.nvm/versions/node/*/bin/node \
    /opt/homebrew/bin/node /usr/local/bin/node; do
    if [ -x "$c" ]; then echo "$c"; return 0; fi
  done
  if [ -n "${DSH_NODE_EXECUTABLE:-}" ] && [ -x "$DSH_NODE_EXECUTABLE" ]; then echo "$DSH_NODE_EXECUTABLE"; return 0; fi
  return 1
}

meic_cleanup_node() {
  if [ -n "${MEIC_NODE_SHIM_DIR:-}" ] && [ -d "$MEIC_NODE_SHIM_DIR" ]; then
    rm -rf "$MEIC_NODE_SHIM_DIR"
    unset MEIC_NODE_SHIM_DIR
  fi
}

# 设置 node（必要时用 Electron 的 node 模式或临时 wrapper），打印实际解析路径。
meic_setup_node() {
  local n major existing shim
  n="$(meic_find_node)" || {
    echo "[meic] 未找到 Node.js 18+。安装 Node 22+ 或设置 MEIC_NODE 到可执行文件。" >&2
    return 1
  }
  export MEIC_NODE="$n"
  if [ "$(basename "$n")" = "DeepSeek Harness" ]; then
    export ELECTRON_RUN_AS_NODE=1
  fi
  major="$("$n" -p 'process.versions.node.split(".")[0]' 2>/dev/null || true)"
  if ! [ "${major:-0}" -ge 18 ] 2>/dev/null; then
    echo "[meic] 需要 Node 18+，当前: $n ($major)" >&2
    return 1
  fi
  existing="$(command -v node 2>/dev/null || true)"
  if [ "$existing" != "$n" ]; then
    shim="$(mktemp -d "${TMPDIR:-/tmp}/meic-node.XXXXXX")"
    printf '#!/bin/sh\nexec "%s" "$@"\n' "$n" > "$shim/node"
    chmod +x "$shim/node"
    export MEIC_NODE_SHIM_DIR="$shim"
    export PATH="$shim:$PATH"
  fi
  echo "[meic] node=$n (v$major)" >&2
  return 0
}

# 从仓库根或其他工作目录都能找到内置 meic_livo；外部路径仅通过 MEIC_LIVO_ROOT。
meic_setup_livo() {
  local root livo
  root="$(meic_root)"
  livo="${MEIC_LIVO_ROOT:-$root/meic_livo}"
  if [ ! -f "$livo/ros/meic_livo/meic_livo/protocol.py" ]; then
    echo "[meic] meic_livo 不可用: $livo/ros/meic_livo/meic_livo/protocol.py" >&2
    return 1
  fi
  export MEIC_LIVO_ROOT="$(cd "$livo" && pwd)"
  echo "[meic] meic_livo=$MEIC_LIVO_ROOT (内置)" >&2
  return 0
}

meic_python() {
  local root
  root="$(meic_root)"
  if [ -n "${MEIC_PYTHON:-}" ]; then echo "$MEIC_PYTHON"; return; fi
  if [ -x "$root/.venv/bin/python" ]; then echo "$root/.venv/bin/python"; return; fi
  echo python3
}
