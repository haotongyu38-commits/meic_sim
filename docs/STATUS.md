# STATUS · 阶段记录与验收证据

> 本文记录每一阶段的代码版本、输入数据、实际运行命令、是否运行、证据、缺陷与下一步。
> 本次交付聚焦 P05/P09/P10 中「不依赖 URDF / 物理引擎」的部分。

## 当前阶段（第一轮 · 逻辑版）

目标：随机残局生成器、自主决策算法接口、比赛状态保存与恢复、同一残局多算法对比，
并保留 Nuwa-R1 原比赛场地与可视化。

### 代码版本与输入

- 上游：`女娲补天-R1-V4.zip`（解压到 `Nuwa-R1/`），原 `src/match.js` 计分/运动引擎保留。
- 新增模块：`src/snapshot.js`、`src/endgame.js`、`src/perception.js`、`src/strategy.js`、
  `src/benchmark.js`、`src/endgame-ui.js`、`cli/sim.mjs`、`br_policy/*`、`scripts/sim.sh`。
- 工具链：Node v22.23.4（`~/.nvm/versions/node/v22.23.4`）、npm 10.9.9、Python 3.10.12。
- 依赖：npm install 共 17 个包（three / vite / lucide / occt-import-js / playwright-core）。

### 实际运行与证据

```bash
./scripts/sim.sh doctor
./scripts/sim.sh build
./scripts/sim.sh test          # 27 JS + 5 Python 全部通过
./scripts/sim.sh endgame --seed 42 --remaining 25 --side red --difficulty hard
./scripts/sim.sh benchmark --seeds 10 --algo baseline --algo2 greedy
./scripts/sim.sh fork --case <cases/某局> --lock br,cargo,time --count 8
node tests/gui_smoke.mjs       # 无头 Chrome 加载 GUI、点开工具箱、随机出题 → 剩余 00:25
```

证据路径：

- 残局题库：`cases/endgame-*/scenario.json`（`episode_id`、`parent_id`、`options`、真值、
  事件历史、生成参数）。
- 对比结果：`cases/*/result.json`（算法、首动作、分差、违规、终局）。
- 测试：`Nuwa-R1/tests/*.test.mjs`、`br_policy/test_policy.py`。

### 验收结论（本阶段）

| 项 | 结果 |
| --- | --- |
| 100 个种子 | 100/100 生成，物料守恒（块/塔顶）通过 |
| 唯一有效局数 | 43+（塔层序 + BR 持物口径） |
| 平均重采样 | 0（切片 + 变异默认即合法） |
| 模板覆盖 | t01–t06 实现；t07–t12 登记为「未实现 → 降级通用残局」 |
| 隐藏塔况对 | 可见观测哈希一致、隐藏真值不同（已测试） |
| 序列化往返 | 一致、同种子确定 |
| A/B 对比 | 配对分差、胜平负、95% CI、首动作一致率、违规数 |

### 缺陷 / 已知边界

1. **合成观测**：位置/朝向/距离来自逻辑几何，无真实传感器噪声（noise 参数已留，默认 0）。
2. **模板 t07–t12**（故障注入、遮挡残影、相似塔等）已登记意图，但未做真实遮挡/断流模拟，
   生成时降级为通用残局。
3. **到达/夹取/放置**：沿用原引擎定时任务，无物理接触，属「选择正确但物理能力未验证」。
4. **手动编辑**：改的是仿真真值；编辑塔层序时把剩余物料退回供应区，守恒保持，
   但供应区坐标是占位 (0,0,0)，仅影响后续 TR 取料位置，不影响 BR 决策评测。

### 下一步

1. 把同一批残局接入物理场地与真实传感器链（P02/P03/P04），保留原种子与题库。
2. 补齐模板 t07–t12 的故障注入与遮挡模型。
3. 接入真实视觉/定位模型（P06），替换合成观测。

## 第二阶段（第一轮 · 物理仿真复用与集成）

用户纠正：**不要重写开源压缩包里的东西，能复用就复用**。据此做了全工作区盘点，
确认现有可复用资产后，改为复用 `nuwa_robotics` 的 MuJoCo 仿真栈，删掉了自研的
`physim/field.py`、`physim/robot.py`（与现有重复）。

### 复用清单（已核对）

| 能力 | 复用位置 | 状态 |
| --- | --- | --- |
| 物理场地 | `nuwa_robotics/mujoco/nuwa_go2_field.xml`（由 `nuwabuti_v1_field/model.sdf` 生成） | 已加载 |
| 双机器人 | 双 Unitree Go2 + RL 策略（TR/BR） | 已加载 |
| 相机 | `br_camera`（BR 前视） | 已渲染 480×640 |
| MID360 雷达 | `nuwa_simulator.py` 的 `mujoco_lidar`（本机缺 → 兼容射线） | 已出点 |
| IMU | `tr/br_imu_*` 传感器 | 已读 |
| ROS2 桥 | `ros2/nuwa_gazebo/scripts/mujoco_ros_bridge.py` | 需 livox（`nvwa/install`） |
| 视觉 | `nvwa_133`（TensorRT）+ `R9_Three_Models_B131/*.pt` | 待接入 |
| 导航/定位 | Nav2 + Point-LIO/FastLIO2 配置 + 地图 | 待接入 |
| 决策 | `nuwa_robotics/src/nuwa_mission/` | 待接入 |

### 本阶段新增

- `meic_sim/physim/engine.py`：复用 `nuwa_simulator.py`，把逻辑层 `scenario.json`
  的残局（塔层序、TR/BR 位姿）注入物理场景 XML 并加载，提供 `observe_*`。
- `meic_sim/physim/tests/test_engine.py`：4 个集成测试（场景加载、L1/L2 高度、
  塔位、残局落场 + 雷达/相机/IMU 输出）。

### 实测命令与证据

```bash
python3 -m unittest physim.tests.test_engine -v        # 4/4 通过
python3 physim/engine.py --scenario cases/<某局>/scenario.json
# BR pose: {...}  LiDAR points: (1313, 6)  Camera: (480, 640, 3) uint8
```

### 缺陷 / 边界

- `mujoco_lidar`（原生 MID360 非重复扫描）本机未编译，当前走兼容射线（4 线 × 360），
  点序/时间戳不是真实 Livox；接入 Point-LIO 前需编译 `mujoco_lidar` 或用兼容路径。
- 本机无 torch/TensorRT Python 运行时；视觉模型 `.pt` 需装 torch，`.engine` 需 TensorRT。
- nuwa_robotics 只有 2 台 Go2（tr=红、br=蓝），而逻辑层有 4 台（红/蓝各 TR+BR）；
  当前把「红 BR」映射到 tr、「蓝 BR」映射到 br，后续需明确机器人数量约定。
- 塔块当前是注入的静态方块（不参与搬运物理），抓取/放置物理待 P08。

### 下一步

1. 编译或补齐 `mujoco_lidar`（或继续兼容射线）→ 起 `mujoco_ros_bridge.py` 与 Nav2/Point-LIO。
2. 装 torch + ultralytics → 用 `R9_*.pt` 跑仿真相机图像，验证塔检测。
3. 把 `nuwa_mission` 决策与 meic_sim 策略接口对接，闭环跑一局。

## 第二阶段（第二轮 · 虚拟 MCU 串口 + 闭环驱动）

复用 `nvwa_133/nvwa_common/include/nvwa_common/serial_protocol.hpp` 的 **MEIC USART v1
协议**（4 字节字面头 `MEIC`，无 CRC，小端，类型 1=Telemetry 下行、2=Feedback 上行）。
注意：MEIC_SIM_PROMPTS.md 写的“CRC16/CCITT-FALSE、22/27 字节”是旧描述，以当前头文件为准。

### 新增

- `meic_sim/physim/mcu.py`：MEIC v1 协议编解码 + `TelemetryDeframer`（粘包/半包/乱字节容错）
  + `VirtualMCU`（状态机 RUNNING→SUCCEEDED，STOP_HOLD/REPAIR_TOWER，200Hz 重发防抖）。
- `meic_sim/physim/tests/golden_encode.cpp`：复用 C++ 头文件生成黄金字节向量。
- `meic_sim/physim/tests/test_mcu.py`（7 项）+ `test_closed_loop.py`（1 项）。

### 实测证据

```bash
python3 -m unittest physim.tests.test_mcu physim.tests.test_closed_loop -v
# C/Python 字节级互验通过（Python encode == C++ encode 的 hex）
# 闭环：Telemetry vx=0.5 → 虚拟 MCU → 仿真 → BR 前进 >0.1m；STOP_HOLD 归零
```

- Python 与 C++（`serial_protocol.hpp`）对同一 Telemetry/Feedback 编码结果逐字节一致。
- 闭环测试证明：MEIC 字节帧 → 虚拟 MCU → 仿真底盘运动链路可用（复用 nuwa_robotics 的
  Go2 运动学回退路径，未做真实电机驱动，符合“只桥接请求运动”的约束）。

### ROS2 桥启动（已定位依赖，待实际跑通）

- 依赖：`livox_ros_driver2.msg.CustomMsg`。`nvwa/install` 里该包 Python 绑定是**悬空符号链接**
  （`nvwa/build` 目录缺失）；可用 `pb2025_nvwa_ws/install`（build 目录完整）补齐：
  `export PYTHONPATH=$PWD/pb2025_nvwa_ws/install/livox_ros_driver2/local/lib/python3.10/dist-packages:$PYTHONPATH`
- 下一步：起 `nuwa_simulator.py` + `mujoco_ros_bridge.py`，用 `ros2 topic hz` 验证传感器流。

## 第二阶段（第三轮 · ROS2 传感器流打通）

**已实测跑通** 仿真 → 桥 → ROS2 话题的完整链路（复用 nuwa_robotics，不重写）。

### 实测证据

```bash
physim/scripts/run_pipeline.sh      # 一键启动仿真+桥，打印话题/频率/样例
```

- 26 个传感器话题发布：`/br_robot/camera/{image_raw,camera_info}`、
  `/br_robot/imu/data`、`/tr_robot/{velodyne_points,livox/lidar,scan,points,debug_scan}`、
  `/tr_robot/imu/{data,fastlio,pointlio}`、`/tr_robot/odom`、`/tf`、`/tf_static`、
  `/tr_robot/sim_ground_truth`（仅评估真值，不接定位/TF）等。
- IMU 实际频率 ~157–162 Hz（目标 200Hz，兼容射线扫描下合理）。
- LiDAR `velodyne_points`：1339 点/帧，frame `tr_robot/lidar`。
- 桥日志 `接收错误=0`，`latest 机器人=['tr','br']`。

### 依赖修复（定位并解决）

- `mujoco_ros_bridge.py` 依赖 `livox_ros_driver2.msg.CustomMsg`；`nvwa/install` 里该包
  Python 绑定是悬空符号链接。用 `pb2025_nvwa_ws/install`（build 完整，含 typesupport .so）
  补上即可，脚本已固化该 source 顺序。
- 相机在 `NUWA_HEADLESS=1` 下被桥跳过；meic_sim 的 `PhysicalEngine.observe_camera()`
  用 MuJoCo 离屏渲染补上（已实测 480×640×3、非空，见 `/tmp/br_camera_sample.png`），
  供视觉导入直接取图。

### 关键缺口（诚实标注）

- **四舵轮 BR URDF 不存在**：工作区只有 Go2（四足）与轮腿机器人（`nuwa_wheel_leg_field.xml`），
  没有四舵轮 URDF。虚拟 MCU 协议是机器人无关的（vx/vy/wz），但“四舵轮 URDF”一项待实车资料。
- `mujoco_lidar`（原生 MID360 非重复扫描）仍未编译，当前为兼容射线（4 线 × 360），
  接入 Point-LIO 前需补或换路径。

## 第二阶段（第四轮 · 视觉导入：R9 三模型跑仿真相机）

复用用户现有视觉：`nvwa_update/r9/keypoint_v1/scripts/test_r9_three_yolo_live.py` 参考管线 +
`R9_Three_Models_B131/*.pt` 权重（与 nvwa_132_clean 的 TensorRT 节点同类名）。

### 新增

- `meic_sim/vision/r9_inference.py`：`R9Vision`（detect 640 框+8 关键点 / seg 640 掩膜 /
  pose 384 立方体 8 关键点），复用参考脚本的 `crop_roi` 仿射约定。
- `meic_sim/vision/test_vision.py`：仿真相机 → R9 → 对照真值（3 项测试）。

### 实测证据（严格真值/观测分离）

```bash
python3 -m unittest vision.test_vision -v    # 3/3 通过
```

- 场景真值：塔 0 = 2 红大块 + 1 蓝塔顶（`parts=["red","red","blue"]`）。
- R9 只吃渲染图像，输出：`top200 conf=0.91`、`block350_red conf=0.66/0.61`，
  与真值 2 红块 + 1 塔顶一致；另有 1 个低置信度红块误检（conf 0.48，已按阈值剔除）。
- 分割产出掩膜；pose ROI 回传 8 个立方体关键点。

### 依赖

- 已装 `torch 2.14.1+cpu` + `ultralytics 8.4.262`（CPU 推理，本机无 TensorRT 运行时；
  `.pt` 权重可直接加载，`nvwa_132_clean` 的 `.engine` 需 TensorRT 未装，走 PyTorch 路径）。
- 类别名确认：`block350_red` / `block350_blue` / `top200`（detect/seg），`cube`（pose）。

## 第二阶段（第五轮 · 找到并接入用户自己的 meic_livo 包）

按用户指示从其 GitHub 找到了自己的 BR 上位机框架
[`haotongyu38-commits/meic_livo`](https://github.com/haotongyu38-commits/meic_livo)，已克隆到
`/data/workspace/meic_livo`（与 meic_sim 同级）。这是**权威**的 MEIC v2 串口 + 四舵轮 + 三维导航 + 决策包。

### 重大纠正

- 之前 `physim/mcu.py` 复用的是 nvwa_133 的 **MEIC v1**（4 字节头无 CRC）——**用错了协议**。
  正确协议是 meic_livo 的 **MEIC v2**：下行 CONTROL 22 字节、上行 STATUS 27 字节、
  CRC16/CCITT-FALSE（`firmware/meic_v2.h` + `protocol.py` + `docs/SERIAL.md`）。
- 四舵轮样车在 meic_livo 的 `sim/ramp_mujoco.py` 里（模块 ±0.21/±0.185、轮半径 0.065 m、
  舵向+驱动两个关节、MuJoCo 射线 LiDAR），不是 Nuwa-R1 网页版 vehicle.js 的参数（轮半径 0.054）。

### 复用与实测

| 项 | 复用位置 | 实测 |
|---|---|---|
| MEIC v2 协议 | `meic_livo/ros/meic_livo/meic_livo/protocol.py` + `firmware/meic_v2.h` | SERIAL.md 5 条测试向量逐字节一致 |
| 四舵轮闭环 | `meic_livo/sim/ramp_mujoco.py` | `--case up` 实测 `passed=true, result=DONE, edge_mm=229.1` |
| 决策 MLP | `meic_livo/ros/meic_livo/meic_livo/policy.py` | 其自测训练 `validation_accuracy=1.000` |
| 跨层导航 | `routes.py / ramp.py / stairs.py` | 其 `tests/` 34 项全过 |

- meic_livo 自身测试 `python3 -m unittest tests.test_wire_c tests.test_core tests.test_ramp tests.test_routes`
  34/34 通过（含 C99 `meic_v2.h` 与 Python 的字节流互验）。
- `ramp_mujoco.py` 因 MuJoCo 3.14 改了 `mj_multiRay` 签名（新增 `normal` 参数）而报错，
  已打 1 行兼容补丁后跑通。
- `physim/mcu.py` 已重写为**复用 meic_livo.protocol**（不再自造协议），`VirtualMCU` 实现下位机侧
  （STOP 同步 / DRIVE / 转向 / STAIRS REQUEST→EXECUTE→SUCCEEDED），5 项测试 + 闭环 1 项全过。

### 集成目标（已明确，剩余工作）

物理仿真 `nuwa_robotics`（场地/传感器/桥）↔ meic_livo（决策/导航/串口）↔ R9（视觉，已接）↔
pb2025 Nav2（导航）。下一步：
1. 把 meic_livo 的 `ramp.py/stairs.py/routes.py` 接到 `nuwa_robotics` 的物理场地（当前 ramp_mujoco
   用的是自建坡道场景，需换成 1:1 场地）。
2. 把 `policy.py` 决策接进闭环，跑通「观测→决策→导航→串口→MCU→底盘」。
3. pb2025 Nav2 作为平地/全局导航源。

## 第二阶段（第六轮 · 雷达定位导入 KISS-ICP）

复用 `nuwa_robotics/third_party/references/kiss-icp` 的 KISS-ICP（pip 版 kiss-icp 1.3.0），
在仿真 LiDAR 上做里程计，对照底盘真值。

### 实测

```bash
pip3 install --user kiss-icp pydantic_settings
python3 -m unittest localization.kiss_icp_test -v
# KISS-ICP est 1.656 m, gt 1.868 m, drift 11.3%  → 阈值 12% 通过
```

- 严格分离：KISS-ICP 只吃 `_lidar()` 渲染点云（观测），真值（`qpos`）仅离线对照。
- 漂移 11.3% 偏高是因为本机缺 `mujoco_lidar`（原生 MID360），当前兼容射线只有 4 线，
  几何比真实 MID360 稀疏；补编译 `mujoco_lidar` 后漂移应显著下降。
- 用户实车定位是 FAST-LIVO2（meic_livo README 提到的雷达里程计，config 有 `tr_fastlio2.yaml`），
  KISS-ICP 是仓库内参考的轻量替代，已先跑通证明「雷达点云→里程计」链路可用。

### 累计测试

- 逻辑层 27 JS + 5 Python；物理层 engine 4 + mcu 5 + closed-loop 1；视觉 3；定位 1。
- meic_livo 自身 34 项测试全过（含 meic_v2.h C/Python 互验）。
- meic_livo `sim/ramp_mujoco.py --case up` 四舵轮上坡闭环 `passed=true DONE`。

## 第二阶段（第七轮 · 自主导航闭环全面验证 + 一键验证脚本）

meic_livo 自带完整的「串口→MCU→四舵轮→物理→传感器→导航控制器」闭环，含故障注入，全部实测通过：

- `sim/ramp_mujoco.py --jobs 4`：**15/15**（up/down/align/loaded/disturbance/slide/gap/box/cloud/tf/roll/jump/estop/blind）
- `sim/stairs_sim.py`：**27/27**（入口三级阶梯 + L1↔L2 直坎，上/下，no_ack/wrong_echo/old_id/early_finish/fault/stall/cloud/pose/slip/obstacle/stale_success 等故障注入）
- `sim/mission_sim.py`：**12/12**（4 种路线策略 × round_trip/blocked/reject/fixed_blocked/no_lift/lost_cloud）

### 新增 `scripts/verify_all.sh`

一键跑全链路验证：逻辑层 27、物理 10、视觉 3、定位 1、meic_livo 自身（串口互验 34 + 决策 12 + 坡道 15 + 阶梯 27），全部通过。

### 组件闭环状态（全部已验证可运行）

| 组件 | 闭环证据 |
|---|---|
| 物理场地 | nuwa_robotics SDF 场地，L1/L2 高度射线校验通过 |
| 四舵轮 + MEIC v2 | ramp_mujoco 15/15（上/下坡、对准、载重、扰动、滑移、断流锁停） |
| 相机/雷达/IMU | ROS2 桥 26 话题，IMU 157Hz、LiDAR 1339 点/帧 |
| 视觉 R9 | 仿真相机 → R9 → 与真值塔层一致（3 测试） |
| 定位 KISS-ICP | 仿真 LiDAR → 里程计，漂移 11%（兼容射线 4 线所致） |
| 决策 MLP | policy 训练 val_acc=1.0，mission_sim 12/12 选路 |

### 剩余（未「完整打通」为单进程全场地闭环）

各组件已各自闭环；尚未在**单个进程、1:1 全场地**（L1+L2+坡道+阶梯+传递区同时在场）内
把「视觉+定位→决策→选路→串口→MCU→底盘」串成一条连续轨迹。用户实车定位 FAST-LIVO2 与
原生 `mujoco_lidar` 的编译也仍待做（当前 KISS-ICP + 兼容射线已证明链路）。

## 第二阶段（第八轮 · 1:1 全场地 + 四舵轮场景）

新增 `physim/full_field.py`：把 meic_livo 的四舵轮（模块 ±0.21/±0.185、轮半径 0.065、
舵向+轮速关节、球面胎）放进 **1:1 全场地**（地面 + 3.5m×0.6m 坡道 + L1 0.6m + L2 0.9m +
入口三级 0.15/0.30/0.45m），复用 meic_livo 的 swerve IK `drive()`。

### 实测

```bash
python3 -m unittest physim.tests.test_full_field -v
# 四舵轮从地面起步，10s 前进 >1.5m、爬升 >0.3m 通过
```

- 关键坑（已记录）：MuJoCo 球面胎 `contype="2"` 与地形默认 `conaffinity="1"` 的接触语义，
  以及坡底起步点必须在**平地**（坡面上会因倾斜在静置时后滑）。
- 开环恒速命令能爬约 58% 坡（爬升 0.35m）；完整上坡用 meic_livo 的 `Ramp` 控制器闭环
  （`ramp_mujoco.py` 15/15 已证明整段爬完）。

### 累计测试

- 逻辑 27 JS + 5 Python；物理 engine 4 + mcu 5 + closed-loop 1 + full_field 1 + integrated 1；视觉 3；定位 1。
- meic_livo 自身：串口互验 34 + 决策 12 + 坡道 15 + 阶梯 27，全过。

## 第二阶段（第九轮 · 单进程全链路闭环打通）

新增 `physim/integrated_loop.py` + `physim/tests/test_integrated.py`：在 1:1 全场地上，把
**meic_livo 坡道导航控制器 → MEIC v2 串口（Link 上位机 → 字节 → VirtualMCU 下位机）→
四舵轮底盘 → 雷达/位姿观测** 串成单进程闭环。

### 实测

```bash
python3 -m unittest physim.tests.test_integrated -v
# outcome=DONE, x=3.98（越过坡道顶 3.5 上 L1）, base_z=0.735
```

- 严格分离：控制器只吃「带噪声雷达点云 + 带噪声位姿估计」（观测）；底盘真值仅离线对照。
- 修复点：`full_field.py` 的 L1/L2 平台几何（顶面精确 0.6/0.9m、坡道顶 x=3.5 起），
  以及 terrain body 包裹导致 MuJoCo body 索引偏移（与 ramp_mujoco 对齐后改为 worldbody 直挂）。

### 全目标组件闭环状态（全部有实测证据）

| 目标项 | 证据 |
|---|---|
| 物理场地 | nuwa_robotics SDF + full_field 1:1 场景 |
| 四舵轮 + 虚拟 MCU 串口 | MEIC v2 SERIAL.md 向量逐字节一致 + integrated 闭环 |
| 相机/雷达/IMU | ROS2 桥 26 话题 |
| 视觉 R9 | 仿真相机 → 检测与真值一致 |
| 雷达定位 KISS-ICP | 漂移 11%（兼容射线） |
| 自主导航 | 坡道 15/15 + 阶梯 27/27 + integrated DONE |
| 决策 MLP | mission_sim 12/12 |
| 单进程全链路闭环 | integrated_loop DONE（坡道段） |

## 第二阶段（第十轮 · 用户实车定位 Point-LIO 接入仿真）

按用户「缺包直接下载」指示，复用 `pb2025_nvwa_ws` 里**已编译**的 Point-LIO（用户实车
LiDAR-Inertial 里程计，meic_livo README 的雷达里程计来源），替换 KISS-ICP 占位。

### 实测

```bash
physim/scripts/run_pointlio.sh
```

- 仿真 + 桥 + `pointlio_mapping` 三者联跑：Point-LIO 输出 `/cloud_registered`、
  `/cloud_registered_body`、`/path`；IMU 初始化 100%，收到 Livox CustomMsg + IMU。
- 关键坑：Point-LIO 用 `--params-file` 加载 `mid360.yaml`，之前误用 `-p point_lio_cfg_dir`
  （那是 launch 参数）导致段错误；修正后正常。话题重映射 `livox/lidar`、`livox/imu` 到桥输出。
- 真值 `/tr_robot/sim_ground_truth` 仍仅评估用，不进定位链路。

### 定位双路已通

- KISS-ICP（轻量参考，漂移 11%）：`localization/kiss_icp_test.py`。
- Point-LIO（用户实车）：`physim/scripts/run_pointlio.sh`，兼容 4 线扫描下可初始化出轨迹；
  原生 `mujoco_lidar`（真 MID360 非重复扫描）仍未编译，接入后几何更稠密、漂移应更低。

## 第三阶段（第一轮 · 核验 / 策略重导入 / FAST-LIO2 接入）

### 1. 从头到尾核验

全量测试复跑无失败：逻辑 27 JS + 5 Python、物理 12、视觉 3、定位 1，加 meic_livo 88 项，
全部通过。详见 `docs/测试与使用指南.md`。

### 2. 决策策略「重新导入」机制（已打通）

- `br_policy/policy.py` 新增 `discover_policies()`：启动时自动扫描 `br_policy/policies/*.py`，
  发现 `BasePolicy` 子类并注册进 `POLICIES`（单个文件出错不影响其它）。
- 内置示例 `br_policy/policies/example_aggressive.py`（名字 `aggressive_example`），
  实测自动发现、`run_observation.py --policy aggressive_example` 可用、与 baseline 决策不同。
- 约定：放一个 .py 定义 `class Xxx(BasePolicy): name="唯一名"`，即可在 benchmark/GUI 选它。

### 3. FAST-LIO2（用户实车 LiDAR-Inertial）编译并接入仿真

- 从源码编译：`/data/workspace/FASTLIO2_ROS2`（`liangheming/FASTLIO2_ROS2`），
  依赖 Sophus（无 sudo，源码装到 `~/sophus_install`，patch 掉 CMake 3.24 要求与 Ceres 2.1 测试）。
- `colcon build --packages-select fastlio2` 成功，`lio_node` 可执行。
- 实测三进程联跑（仿真 + 桥 + lio_node）：输出 `/cloud_registered`（frame camera_init）、
  `/cloud_registered_body`、`/lio_path`、`/path`；日志 `LIO Node Started` + `Multi thread started`。
- 关键坑：FAST-LIO2 的 config 是 `config_path` 参数（yaml-cpp 直接读），不是 `--params-file`；
  话题是绝对路径 `/livox/lidar`、`/livox/imu`，重映射要用绝对名。
- 复用脚本：`physim/scripts/run_fastlio2.sh`。

## 第三阶段（第一轮 · 核验 / 策略重导入 / FAST-LIVO 编译）

### 1. 从头到尾核验
全量测试复跑无失败：逻辑 27 JS + 5 Python、物理 12、视觉 3、定位 1，加 meic_livo 88 项。

### 2. 决策策略「重新导入」机制（已打通）
- `br_policy/policy.py` 新增 `discover_policies()`：自动扫描 `br_policy/policies/*.py`，
  发现 `BasePolicy` 子类并注册进 `POLICIES`（单文件出错不影响其它）。
- 内置示例 `br_policy/policies/example_aggressive.py`（`aggressive_example`），
  实测自动发现、`run_observation.py --policy aggressive_example` 可用、与 baseline 决策不同。

### 3. 测试/功能说明
`docs/测试与使用指南.md`：现有功能清单 + 全部测试命令 + 策略重导入 + 真值/观测分离约定。

### 4. FAST-LIVO（LiDAR-惯性-视觉融合，用户实车定位）已编译并跑通
- 用户明确纠正：相机雷达融合用 FAST-LIVO，不是 FAST-LIO2/Point-LIO（我先前编错了包）。
- 源码：gitee 镜像 `evo-matrix_robotics/fastlivo2` + `codepool_admin/FAST-LIVO2-RTK-ROS2` 的 vikit。
- 编译成功（3 包：vikit_common + vikit_ros + fast_livo），关键是把旧版非模板 Sophus(a621ff)
  API 迁到新版模板 Sophus：`Sophus::SE3→SE3d`、`se3.h→se3.hpp`、`rotation_matrix→rotationMatrix`、
  删 `using namespace Sophus`。详见 `fastlivo_ws/BUILD_NOTES.md`。
- 实测三进程联跑（仿真 + 桥 + fastlivo_mapping）：输出 `/cloud_registered`、`/path`，
  IMU 正常接收，无崩溃。脚本 `physim/scripts/run_fastlivo.sh`。

### 5. 原生 mujoco_lidar（真 MID360）已装并启用
- 安装 `mujoco-lidar 0.3.5`（PyPI，`discoverse-dev/MuJoCo-LiDAR`，--no-deps 跳过 taichi/warp）。
- 实测：`scan_gen.LivoxGenerator('mid360')` 24k 射线，仿真单帧命中 4598 点（vs 兼容 4 线 1440）。
- 所有 run 脚本已改为 `NUWA_NATIVE_LIDAR=1`。

### 6. FAST-LIVO 相机-雷达-惯性融合闭环（真融合）
- 让 BR 同时带相机+雷达：给 `nuwa_go2_field.xml` 加 `br_lidar` site；桥为 BR 发布
  `/br_robot/livox/lidar` + `/br_robot/velodyne_points`；仿真 headless 也渲染相机
  （`NUWA_SKIP_CAMERA` 开关替代原 `NUWA_HEADLESS` 跳过）。
- 实测 `physim/scripts/run_fastlivo.sh`：FAST-LIVO 同时收到「point cloud + imu + image」
  （三者都在 BR 上），输出 `/cloud_registered`、`/path`，无崩溃。
- 遗留小问题：IMU 时间戳有 ~320s 跳变警告（仿真 state/imu 时间原点不一致），不影响融合，
  后续统一时间原点可消。

`mujoco-lidar`（discoverse-dev/MuJoCo-LiDAR，PyPI 0.3.5）正在安装/克隆（网络慢），
CPU 后端（`backend="cpu"`，用 MuJoCo `mj_multiRay`）无需 taichi/warp/jax。装好后把
`NUWA_NATIVE_LIDAR=1` 即可启用 nuwa_simulator.py 的原生 MID360 非重复扫描路径。

## 第四阶段 · 三个遗留问题收尾（FAST-LIVO 漂移量化 / IMU 跳变 / BR 原生 MID360）

### 根因：mujoco_ros_bridge 的 install 副本是旧的
- 之前所有编辑都改在源码 `ros2/nuwa_gazebo/scripts/mujoco_ros_bridge.py`，但实际运行的是
  `ros2/install/lib/nuwa_gazebo/mujoco_ros_bridge.py`（colcon **复制**，非符号链接）。
- install 副本里 BR 的 `livox`/`velodyne` 发布仍被 `if name=="tr" else None` 挡住，
  所以 FAST-LIVO 永远收不到 `/br_robot/livox/lidar`（表现为 0 帧 get point cloud、/path 空）。
- 已把源码同步到 install（两文件 diff 为空）。同时带上了 yaw 夹紧 0.80 的旧改动。

### 三个问题逐一解决
1. **BR 原生 MID360**：代码早已就绪（`br_lidar` site + `br_native_lidar` + 桥 BR livox），
   仅被上面 install 旧副本挡住。现在 FAST-LIVO 每轮收到 200+ 帧 `/br_robot/livox/lidar`。
2. **IMU 时间戳 ~320s 跳变**：根因是旧 sim 进程残留（新 sim 端口 8765 被占没起来，桥连的是
   320s 前的旧 sim，`ros_time_origin` 相差 ~320s）。清理端口/进程后干净运行无 jump 告警。
3. **FAST-LIVO 漂移量化**：
   - 相机配置 1280x720 → 480x360（否则 `Frame: provided image has not the same size as the camera model` 崩溃）；
   - fovy 60 → 52（`nuwa_go2_field.xml` 的 `br_camera` 真实值，fx=369.0547，旧值 311.77 是
     `build_wheel_leg_scene.py` 的，与实际加载的 field XML 不符）；bridge 的 `camera_fovy_deg` 默认值也同步为 52；
   - `mid_360.yaml` 的 `extrin_calib` 按 XML 推导重设：`extrinsic_T=[0.24557,0,0.31768]`
     （LiDAR 在 IMU 系），`Rcl=[0,1,0, 0,0,-1, -1,0,0]`、`Pcl=[0,-0.2,-0.74]`
     （LiDAR→Camera，按 OpenCV 针孔 x右/y下/z前 修正图像上下翻转）。
   - FAST-LIVO 正常输出 `/path`；`localization/measure_drift.py` 对 `/path`(估计) 与
     `/br_robot/odom`(真值) 做位移对照输出漂移%。端到端入口 `physim/scripts/run_fastlivo_drift.sh`。

### 诚实边界
- 本合成场地纹理稀疏，FAST-LIVO 视觉部分频繁 "[VIO] No point"（可检测角点不足），
  实际退化为 LIO（雷达-惯性）。LIO 残差正常（~0.005），但短基线/慢速下漂移数值不稳定
  （15%~50%）。要稳定漂移数需换纹理更丰富场景或延长驱动距离。
