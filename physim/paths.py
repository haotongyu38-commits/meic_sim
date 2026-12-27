# -*- coding: utf-8 -*-
"""仓库相对路径解析（P01）。

- 默认只使用仓库内置 meic_livo，避免同时 import 两份。
- 需要外部副本时只通过显式环境变量 MEIC_LIVO_ROOT 切换；
  入口会打印最终解析路径和实际 import 来源。
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def resolve_meic_livo(explicit: str | os.PathLike | None = None) -> tuple[Path, Path]:
    """Return (meic_livo_root, ros_package_parent)."""
    raw = explicit or os.environ.get("MEIC_LIVO_ROOT")
    root = Path(raw).expanduser().resolve() if raw else (ROOT / "meic_livo").resolve()
    ros = root / "ros" / "meic_livo"
    if not (ros / "meic_livo" / "protocol.py").is_file():
        raise RuntimeError(
            f"meic_livo 不可用: {root}（期望 {ros}/meic_livo/protocol.py）。"
            "默认应使用仓库内置 meic_livo；外部路径请显式设置 MEIC_LIVO_ROOT。"
        )
    return root, ros


def ensure_meic_livo(explicit: str | os.PathLike | None = None) -> tuple[Path, Path]:
    root, ros = resolve_meic_livo(explicit)
    entry = str(ros)
    if entry not in sys.path:
        sys.path.insert(0, entry)
    return root, ros


def meic_livo_sim_path() -> Path:
    root, _ = resolve_meic_livo()
    return root / "sim"


def print_resolution(prefix: str = "[paths]") -> tuple[Path, Path]:
    root, ros = ensure_meic_livo()
    print(f"{prefix} meic_livo_root={root} ros_package_parent={ros}")
    try:
        import meic_livo.protocol as protocol
        print(f"{prefix} meic_livo.protocol={Path(protocol.__file__).resolve()}")
    except Exception as exc:  # noqa: BLE001
        print(f"{prefix} meic_livo.protocol import FAILED: {exc}")
    return root, ros
