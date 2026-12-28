# meic_sim 全量回归测试视频（2026-12-28）

文件：`all_tests.mp4` · 1280×720 · 10 fps · 95.7 s · 8.3 MB

| 时间 | 内容 |
|---|---|
| 00:00 | 标题 + 当前能力/验证摘要 |
| 00:03 | S1 原版场馆 + 四台原版 TR/BR + 合法中局动态道具（9 塔位 21 件 + 7 箱 + 1 球） |
| 00:07 | S2 四车机构（lift/reach/wrist/jaw×2，20 DOF，24 碰撞盒，wrist ±π） |
| 00:12 | S2b 抓取→抬升→堆塔→释放（stock 红块 → tower7 layer1；V4 red 455→480） |
| 00:16 | S3 D455 RGB-D → 塔层 `blue/blue/blue` → maxprofit `flip tower2` → PB2025 导航 → 腕翻 → 重拍 `blue/blue/red`（+40/−40） |
| 00:23 | S4 V4 完整计分（transport/塔/球250/保护法则/终局排序；初始 455/350 的旧 705 球分修正） |
| 00:31 | meic_livo Ramp + Stairs 全场地联测（D455 RGB-D / MID360 / IMU / 轮编码器；力作动器 stair lift） |
| 01:27 | S5 全量验证结果 + 算法来源（NVWA b132 / PB2025 / meic_livo） |

数据来源（当前仓库实测）：
- `verify_all --run-id b132-map-final2-20261228`：PASS 4 / FAIL 0 / BLOCKED 4 · logic 66 · physics 97
- audit seeds 100：0 反例；ramp 10/10、stairs 10/10 seeds DONE
- V4 计分：初始 455/350；堆块 480/350；翻帽 495/310；ball_owner=blue 时 blue 600
- 相机闭环真实 D455 帧见 00:16 段（左：翻转前；右：翻转后）
- 生成脚本：`scripts/render_all_tests_video.py`；本 README 与 `meta.json` 为同一 run 产物。
