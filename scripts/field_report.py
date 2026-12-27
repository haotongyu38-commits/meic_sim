#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""P06 场地一致性报告：写 artifacts/P06-field/（JSON + 高度差热图）。"""
import gzip
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from physim.field_consistency import compare_heights, edge_table, heatmap_png  # noqa: E402


def main():
    report = compare_heights()
    edges = edge_table()
    out = ROOT / "artifacts" / "P06-field"
    out.mkdir(parents=True, exist_ok=True)
    # 全部 10k+ 采样行压缩保存（大文件留本地）；summary 不含 rows，便于 commit/浏览。
    with gzip.open(out / "field_consistency_rows.json.gz", "wt", encoding="utf-8") as f:
        f.write(json.dumps(report, ensure_ascii=False))
    summary = {k: v for k, v in report.items() if k not in ("rows", "mismatches")}
    summary["mismatch_samples"] = report["mismatches"][:20]
    (out / "field_consistency.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2))
    (out / "edge_table.json").write_text(json.dumps(edges, ensure_ascii=False, indent=2))
    heatmap_png(report, out / "height_delta_heatmap.png")
    print(json.dumps({k: report[k] for k in ("field_id", "status", "samples", "max_abs_delta_mm",
                                             "mismatch_count", "tolerance_mm")}, ensure_ascii=False))
    return 0 if report["mismatch_count"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
