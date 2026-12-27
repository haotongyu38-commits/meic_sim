#!/usr/bin/env bash
# 一键验收入口。直接运行或从任意工作目录运行：scripts/verify_all.sh [--groups ...]。
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=lib.sh
source "$HERE/lib.sh"
trap meic_cleanup_node EXIT
ROOT="$(meic_root)"
meic_setup_node || exit 1
meic_setup_livo || exit 1
PY="$(meic_python)"
echo "[verify] root=$ROOT python=$PY" >&2
cd "$ROOT"
exec "$PY" "$HERE/verify_all.py" "$@"
