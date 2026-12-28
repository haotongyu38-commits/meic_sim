# 外部算法来源与接入状态

| 模块 | 用户给定来源 | 本次使用/状态 |
|---|---|---|
| 视觉 | `haotongyu38-commits/nvwa` 分支 **b132-seg-v3**（commit `b9652de46a`, 2026-12-27） | 已读取其 `nvwa_interfaces/TowerState`, `EightTowerWorld`, `TowerLayerEvidenceArray` 契约和 `/br/world/eight_towers`。新增 `physim/nvwa_b132_bridge.py` 接收真实 b132 `EightTowerWorld` JSON（`observed[].layers_bottom_to_top/top_orientation/verified` + `observed_fresh`），`top_orientation=RED_UP/BLUE_UP/MIXED/UNKNOWN` 按 b132 语义处理。**本机无 ROS 2/TensorRT 10 与 b132 `.engine`，尚未运行 b132 节点本身**；现 D455 颜色检测仍作为无 b132 输出时的本地回退 |
| 导航 | `haotongyu38-commits/nvwa-pb2025-*` 系列（PB2025 / SMBU-PolarBear，定制分支 `nvwa/w1-customization`） | 已移植 `nvwa-pb2025-pb_omni_pid_pursuit_controller`（上游 `b542c5794b91`）的 omni PID pursuit 控制器到 `physim/pb2025_nav.py`（PID、lookahead、circle-segment interpolation、旋转对准、approach 减速、路径裁剪）；D455 相机闭环的 L1 平层行驶改走它。**未运行 ROS 2 Nav2/Point-LIO/GICP**（环境没有 ROS 2） |
| 规划器 | 用户改过的 `meic_livo`（本仓库内置 `meic_livo/`） | Ramp/Stairs/routes.Journey 直接调用其 `meic_livo` 代码；本次未替代 |
| 上位机高层策略 | 用户自己的 BR 策略（本仓库 `br_policy` / `Nuwa-R1` strategy） | `br_policy/policies/` auto-discovery；`upper_code/` Python 文件直接进 D455 相机闭环（`scripts/test_camera_policy.py`） |

## b132 接口对接要点

- 话题（b132 源码）：`/br/world/eight_towers`（`nvwa_interfaces/EightTowerWorld`）；
  `observed` 8 项，`tower_id` 1..8，字段 `layers_bottom_to_top`（底→顶）、`top_orientation`
  （`RED_UP`/`BLUE_UP`/`MIXED`/`UNKNOWN`）、`confidence`、`verified`；`observed_fresh[i]` 过期则丢弃。
- 我们的 `physim/nvwa_b132_bridge.py::observation_from_b132_world` 把该消息转成
  `meic_sim.observation.v2`，可喂给 maxprofit / 用户上位机 `decide(obs)`。
- **`b132 tower_id/site_id -> 本场地 tower slot` 映射**（按 README/EIGHT_TOWER_WORLD.md 核实）：
  b132 README 明确“Site id 1..8 is fixed by the field configuration”，而
  `field/field_geometry.yaml` 的 `tower_sites` 是空模板（注释 exactly eight when populated），
  B54_GEOMETRY_TASKBOOK 还写明“十塔位说法未核实，不填虚构坐标”。因此上游**没有**给出
  可用的 8 塔→本场地 10 slot 官方映射。桥接不再猜 id：优先用 `TowerState.observed_pose`
  （map 坐标）匹配最近塔位（兼容 y=-z / y=z 两种 z 约定），其次才用
  `config/b132_site_map.json` 显式配置；都没有就丢弃为 unknown。

## PB2025 controller 接入

- 上游源码：`.../nvwa-pb2025-pb_omni_pid_pursuit_controller` branch `nvwa/w1-customization`；
  upstream commit `b542c5794b91`；`src/omni_pid_pursuit_controller.cpp` 与 `src/pid.cpp`。
- Port：`physim/pb2025_nav.py`；`grasp_place.drive_base_to_pb2025` 生成 dense waypoint
  global path（代替 Nav2 global plan），在 L1 上调用 PB controller → `full_field.drive`。
- 当前已替换相机闭环/自主翻塔的平层 drive（`run_camera_flip` / `run_autonomous_flip`）。
- 未移植：Nav2 costmap 碰撞检查、TF2、Nav2 global planner、costmap collision、curvature
  limitation（直线/少量 waypoint 路径；由原 ROS 包在完整部署中负责）。
