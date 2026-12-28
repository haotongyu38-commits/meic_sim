# 2026-12-28 晚 · 用户驳回后的返工状态（先止损，再重做）

## 用户指出的问题（成立，已作废）

1. **上台阶是假物理**：上一版 `run_stairs` 用 `data.qfrc_applied[2]` 直接给 base 施加升力
   （force actuator），竖直 `qpos[2]` 被力控“托”上去；四个轮子没有随台阶接触承重，
   车看起来“飞上去了”。`climb_front/rear` 大滚轮是收起状态（contype=0），只作装饰。
2. **上台阶轨迹与台阶地形不符**：用当前代码实测 `route.path()` vs 实际轨迹的 3D 剖面图
   显示：上坡 max |z_error|=0.0086 m / rms=0.00225 m；上台阶 max |z_error|=**0.190 m**、
   rms=0.0898 m，实际 z 是斜线而非阶梯 → 明确证明轮子未逐级承重。
3. **翻塔使用 weld 吸气式吸附**：`grasp_*` weld equality 让塔帽/积木直接锁到 wrist_link，
   不是夹爪摩擦抓取；腕部翻转虽然转对了 Rzz，但抓取不是刚体接触。上一版“weld 抓取”
   说明和“翻塔成功”验收均来自该假抓手。
4. **视频/验收走偏**：`artifacts/all-tests-20261228/all_tests.mp4` 用上述假上台阶画面
   当“全量测试”，且没有 RViz 路径对照；该视频与相关“全量 PASS”叙述**作废**。
5. **没有真正跑用户的全栈**：NVWA b132 真实 ROS/TensorRT 节点未运行（只写了输出桥）；
   PB2025 只移了 omni PID controller（未跑 Nav2/Point-LIO/GICP）；自主导航没有
   从视觉→决策→全局路径→执行的全栈验收。

## 本次已做的真实修正

- **去掉 weld**：`competition.py` 删除 28 个 `grasp_*` weld equality；`grasp_place.py`
  全链路改成 **真实夹爪碰撞+摩擦抓取**（jaw slide range 下探到 −0.12 m，jaw collision
  friction=1.5）。实测：
  - 200 mm 帽：闭合 q≈−0.089 接触帽两侧 → lift → wrist π → 放回；最终 Rzz=−1、
    帽落回 z≈1.397；无 weld、`weld_active_after=False`；
  - 350 mm 红块：闭合 q≈−0.014（被块挡住）→ lift z +0.34 m → 放 tower7；
  - `test_competition_grasp.py` 3 项、`test_camera_perception.py`、`test_v4_score.py`、
    `test_pb2025_nav.py` 共 12 项通过。
- **新增路径对照图**（RViz-style，非 RViz 截图；本机无 ROS 2/RViz）：
  - `scripts/plot_route_vs_actual.py` + `artifacts/route-rviz-20261228/{ramp,stairs}_path_vs_actual.png`
  - 用 `meic_livo` 的 `route.path()`（`/meic/route/path` 同源）作为 planned；MuJoCo
    `trace` 的 x/y/z 作为 actual；含 3D 地形、顶视、沿程剖面、z/横向误差；
  - Ramp：max |z err|=0.0086 m，rms=0.00225 m（正常）；
  - Stairs：max |z err|=0.190 m、rms=0.0898 m（**当前机构未通过，待重做**；
    `stairs_path_vs_actual.png` 标题已标 `mechanism pending redo`）。

## 正在重做（尚未完成，不能再算 PASS）

- **丝杆中间轮顶升**：按用户描述的 RoboCon 方案重做：
  竖直丝杆（prismatic z） + 中置辅助轮（驱动/顶升），顶起底盘让四轮跨上台阶；
  中轮收回后至少 4 个轮子落在台阶上；用真实接触力/轮底高度逐级验收，禁止
  `qfrc_applied` 虚拟升力。需要参考图/行程尺寸确认（见下）。
- **翻塔顶自由度**：保留真实 wrist roll（绕夹爪中心 x 轴 ±π），但必须配真实摩擦夹爪
  （已完成本轮）；URDF 也要同步补 wrist + 丝杆机构。
- **RViz 真实路径**：本机无 ROS 2；先给同源 `route.path()` 的 3D/2.5D 对照。
- **全栈自主导航**：PB2025 Nav2/Point-LIO/GICP + b132 实机节点尚未运行；b132 需要
  ROS 2 Humble + TensorRT engine；当前只有输出契约桥 (`nvwa_b132_bridge.py`)。

## 需要用户确认/参考

- 用户提到“RoboCon 别的学校的开源图/丝杆中间轮”：请发一个参考图、视频或链接
  （本机 web search API 返回 401，只搜到 RoboCon 官网，没定位到具体结构）。需要确认：
  - 中置轮是**单轮还是左右/前后双轮**？
  - 丝杆行程、轮径、安装位置（前后/左右）？
  - “至少 4 个轮子支撑在台阶上”指顶升到位后 4 个原轮在同一级/跨级接触吗？
- b132 实机节点与 `.engine` 权重、PB2025 ROS 2 工作区在本机都不存在；若要真跑全栈，
  请给出路径/权重或允许在具备 ROS 2 的机器上执行。
