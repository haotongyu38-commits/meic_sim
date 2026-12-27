# P06 场地剖面核对记录（2026-12-27）

## 已确认的事实

- 基线 `Nuwa-R1/src/match.js::heightAt` 与 `nuwa_robotics/mujoco/nuwa_go2_field.xml`
  在审查脚本的 8 个抽查点相差最大 **150.0 mm**：
  - 入口三级踏面：XML 相对网页低一档 150 mm；
  - 坡道：z=1.0 处 XML 0.34286 m vs 网页 0.29143 m；
  - L1→L2：XML 有 0.75 m 中间踏面，网页是 0.60 m 直坎。
- 本轮**没有取得**组委会 V4 有效规则 PDF 正文、附录、答疑或现场实测图。
  因此不能判断 web_v4 与 xml_field_baked 哪一套是施工正确值。

## 处理

- 新增可信数据源 `config/field.yaml`（`schema: meic_sim.field.v1`）：
  - `profiles.web_v4`：继承自 `c8f760e` `match.js::heightAt`，`status: inherited_unsanctioned`；
  - `profiles.xml_field_baked`：把原 XML 原样保存在
    `nuwa_robotics/mujoco/nuwa_go2_field.xml_field_baked.xml`，仅对照；
  - `active: web_v4` 是**显式选择的仿真配置**，不是“官方核准值”。任何比赛配置在取得
    规则资料后必须由人确认再改 active/field_id。
- `scripts/generate_field.py` 从 active profile 生成：
  1. `Nuwa-R1/src/field.generated.js`（`heightAt`；`match.js` re-export 它）；
  2. `nuwa_robotics/mujoco/nuwa_go2_field.xml` 的地形/踏面/坡道/交接区碰撞与可视盒子
     （同一源；脚本幂等，总是从 legacy XML 重新生成）。
- 生成后差异（`artifacts/P06-field/field_consistency.json`（完整行在本地 .gz））：
  - 覆盖左右通道、各级踏面、坡口/坡顶、L2 边缘、10 个塔位、球座、交接区，共 10136 个
    地形采样点（跳过栏杆/隔断/中央基座等非行驶面碰撞体）；
  - 最大 |Δh| = **1.74 mm**（阈值：平面内部 ≤5 mm、边沿 ≤10 mm）；
  - 8 个审查点全部 ≤1.74 mm（阈值 10 mm）。
- `xml_field_baked` 在 `(-3.5, 2.55)` 为 0.0 m，而 web_v4 为 0.15 m，两者独立测试。
  它们没有合并汇总成绩；`field_id` 必须写入运行 manifest。

## 剩余未决

- 没有任何官方图纸/PDF，因此仍是 `inherited_unsanctioned`，不能标成 surveyed / 实测。
- 每层 Nav2 掩膜、坡道中心线、评分参考点在本轮只做文档/配置级对齐；真实 ROS Nav2 与
  `meic_livo` 路线参数需在有 ROS 环境时按同一 `field_id` 再验（P11/P15）。
- 未做相机/雷达在两侧场地的重投影对齐；这属于实车外参/P08 的后续。

## 复现命令

```bash
./scripts/sim.sh doctor
.venv/bin/python scripts/generate_field.py
.venv/bin/python -m unittest physim.tests.test_field_consistency -v
.venv/bin/python tools/meic_sim_audit.py . --seeds 100
```
