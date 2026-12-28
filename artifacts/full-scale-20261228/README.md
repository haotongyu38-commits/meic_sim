# full-scale-20261228 全量复核

- `verify_all.sh --run-id full-scale-20261228` → PASS 4 / FAIL 0 / BLOCKED 4 / SKIPPED 0：
  logic 60（52 JS + 8 Python policy）、physics 69、meic_livo_sim 三组场景、ui_offline 浏览器烟测通过。
  BLOCKED: meic_livo 需 PTY（本机沙箱拒绝）、vision（缺 torch/ultralytics/R9）、localization（缺 kiss_icp）、ros（无 ROS 2）。
- `tools/meic_sim_audit.py . --seeds 200` → rc=0，errors={}，counterexamples=0（`audit-seeds200.json`）。
- 多 seed：原版完整场地上坡 10/10 DONE（估位误差 1.33–3.06 mm）；上台阶 10/10 DONE；
  旧 full_field 坡道 5/5 DONE（`seed_sweep_*.json`）。
- 资产：arena 101 组 / 27,426 tris / 7 贴图；4 台原版车（各 9 link × 56 组）；所有 OBJ/PNG 存在。
  模型：nbody=144 / ngeom=405 / nmesh=325 / ntex=7 / nq=60 / nu=32。
- `verification_summary.json` 是机器可读总表；`test_results.json`、`manifest.json`、`replay.json`、
  `*.log` 是原始终端证据。`docs/STATUS.md`、`docs/ACCEPTANCE.json` 同步记录。
- 已知未完成（不是本轮 PASS 的范围）：四车机构动力学、动态塔块/球/道具、完整决策树、R9 视觉识别、实车标定。
