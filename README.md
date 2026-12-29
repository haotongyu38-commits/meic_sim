# 女娲补天 BR 仿真平台（meic_sim）

> **[V6 原版场馆、随机残局与三星轮回放](docs/ARENA_V6.md)**　运行 `(cd Nuwa-R1 && npm ci && node build-offline.mjs) && python3 scripts/export_arena_replay.py Nuwa_BR_V6.html`。

> **[四排八轮爬阶 URDF 和接触试验](docs/STAIR_GEAR.md)**　运行 `python3 scripts/stair_bench.py --video stairs.mp4 --output stairs.json`。

> **[BR 实时仿真 + RViz 双窗口调试](docs/BR_LIVE.md)**　运行 `ros2 launch ./scripts/br_live.launch.py`，按空格开始。

> [BR 传感器采集、FAST-LIVO 参数、RViz 回放和扩展串口](docs/BR_STREAM.md) · [接触仿真与坡道测试](docs/BR_CONTACT_REWORK.md)

在保留 Nuwa-R1 逻辑层与 Three.js 可视化的前提下，提供随机残局、状态保存/恢复、
同题算法对比，以及 **MuJoCo + MEIC v2 虚拟 MCU + 四舵轮参数化 BR** 的物理/感知闭环。

**先看 [docs/STATUS.md](docs/STATUS.md)**：那里按 `MEIC_SIM_FINAL.md` 的 P00–P15 记录实际
命令、结果、失败原因、未完成项。摘要：[docs/ACCEPTANCE.json](docs/ACCEPTANCE.json)。

> 本机验收环境是 macOS，**没有 ROS 2、R9 权重或真实串口；当前 URDF 来自你提供的 Nuwa-R1-V4.zip 的示意模型，不是实车实测 CAD**。
> 本仓库没有实车验证结论；未运行项标 BLOCKED。查看 [docs/BASELINE.md](docs/BASELINE.md)
> 了解来源版本 `c8f760e` 的 9 个反例和整改结果。

## 演示视频

- **MuJoCo 原版场馆 + 四台原版车（当前物理仿真）**：
  [artifacts/demo-full-field-ramp-stairs/mj_full_field_ramp_stairs.mp4](artifacts/demo-full-field-ramp-stairs/mj_full_field_ramp_stairs.mp4)
  —— `arena.js buildArena` 原版 101 mesh/7 贴图场馆 + 红蓝 TR/BR 四车 + D455 RGB-D/MID360/IMU；
  上坡（真实四舵轮物理 DONE）与上台阶（meic_livo.stairs，DONE，lift 为运动学 assist）。
  对照图：`artifacts/demo-full-field-ramp-stairs/compare_web_vs_mujoco.jpg`。
- **四车机构关节演示**：[artifacts/demo-mechanism/mechanism_demo.mp4](artifacts/demo-mechanism/mechanism_demo.mp4)
  —— 四台原版车各有 lift/reach/ wrist(roll)/jaw_left/jaw_right 5 个机构关节（共 20 DOF / 20 位置伺服；wrist 绕夹爪中心 x 轴 ±π，可物理翻帽），
  q=0 为网页原版姿态；演示 red BR 抬升/伸缩/开合。
- **网页原版比赛场景**：[artifacts/demo-match-20261228/nuwa_v4_match_scene.mp4](artifacts/demo-match-20261228/nuwa_v4_match_scene.mp4)
  —— 压缩包原版 11×11 完整场地（L1/L2、阶梯、10 塔位、红蓝 TR/BR），通过网页「导入模型」
  把 `models/nuwa_r1_v4/br_nuwa_v4_visual.glb`（我们的 URDF 同源网格）载入 BR，4× 跑完整局
  （红 920：蓝 565）；这是原版网页逻辑仿真，不是 MuJoCo 物理闭环或实车。
- 同目录 `urdf_br_mesh_preview.png`：新版 BR URDF 的真实车模网格（来自 `vehicle.js`）。
- 物理坡道段 `scripts/render_sim_video.py` 仅作为 `physics_test` 工具，不是比赛场景演示。

## 一分钟上手

```bash
cd meic_sim
./scripts/sim.sh doctor              # 按 logic/physics/vision/ros 逐项报告
./scripts/sim.sh test                # JS + Python 策略单测
./scripts/sim.sh verify              # 一键验收：真实退出码 + artifacts/<run_id>/
./scripts/sim.sh audit --seeds 100   # 复现/复测审查脚本（9→0）
./scripts/sim.sh build               # 安装依赖并构建 Nuwa-R1.html
```

`scripts/lib.sh` 按 `BASH_SOURCE` 找仓库根，自动定位 Node（DSH/Electron、nvm、系统 node），
并用仓库内置 `meic_livo`。Python 解释器优先 `$MEIC_PYTHON` → 仓库 `.venv/bin/python` →
`python3`。脚本从任意工作目录启动都可以。

Python 物理依赖（一次）：`mujoco==3.14.0`、`numpy<2.5`、`PyYAML`、`Pillow`。
视觉还需 `torch`/`ultralytics` 与 `MEIC_R9_DIR` 指向 R9 三个权重。

## 目录

```
Nuwa-R1/                逻辑层、网页场地、残局工具箱
  src/perception.js     观测 v2：visible / remembered / unknown 三态，输入白名单
  src/endgame.js        残局、模板、锁观测分叉
  src/benchmark*.js     同题对比（JS 同步 / Python 持续进程异步）
  src/field.generated.js  由 config/field.yaml 生成，勿手改
  src/python_policy.js  JSONL 持续 Python 策略进程适配器
br_policy/              Python 策略接口、policies/、policy_server.py
physim/                 MuJoCo 四舵轮、MEIC v2 MCU、通信队列、闭环、场地/机器人配置 reader
meic_livo/              内置 BR 上位机（坡道/阶梯/路线 2D 控制、协议）
config/                 field.yaml、robot.profile.yaml（唯一数据源；不是实测值）
tools/meic_sim_audit.py 用户提供的审查复现脚本（未改逻辑）
artifacts/              每次运行 manifest/日志/测试结果（本地证据）
```

## 四种运行方式（明确区分）

| 方式 | 在哪里 | 说明 |
|---|---|---|
| `logic` | `Nuwa-R1/tests`、`cli/sim.mjs` | 合成观测、逻辑帧时钟、定时动作；快速出题/统计。不是物理闭环 |
| `physics_test` | `physim/tests/test_mcu.py` 等 | 单测协议、四舵轮接触、控制器；部分可用理想证据 |
| `sim_closed_loop` | `physim/integrated_loop.py` | 同一台参数化四舵轮，LiDAR 射线+轮编码器/IMU，真实坡道；当前只覆盖坡道段 |
| `bag_replay` | **未实现** | 目前只有数据库/训练工具骨架；没有实车录包回放入口 |

不同方式的结果不能相加当整车成功率。`logic` 的 ±120° 视觉是合成调试模型。

## 常用命令

```bash
./scripts/sim.sh endgame --seed 42 --remaining 25 --side red --difficulty hard
./scripts/sim.sh retry --case <目录或scenario.json> --algo baseline
./scripts/sim.sh fork --case <目录> --lock br,cargo,time --count 8
./scripts/sim.sh benchmark --seeds 10 --algo baseline --algo2 greedy
# Python 持续进程策略（同 CLI；写 artifacts/<run-id>/ 不写 cases/）
./scripts/sim.sh benchmark --seeds 3 --algo py:acceptance_wait --algo2 baseline --run-id my-run
./scripts/sim.sh pypolicy              # 列出 Python 策略注册表（含版本/自动发现）
./scripts/sim.sh run                   # dev server http://127.0.0.1:5173/
./scripts/sim.sh run headless          # 只验证逻辑引擎可启动
```

- `sim.sh verify [--groups logic,physics,...] [--run-id ...]`：逐命令保留退出码，完整日志在
  `artifacts/<run-id>/<group>-*.log`；`manifest.json` 有环境/指纹/命令；`replay.json` 是失败重放。
  默认必测 `logic,physics`；其它组缺依赖或环境不允许时打印 **BLOCKED**，不打印“全部完成”。
- `sim.sh audit [--seeds 100]`：运行 `tools/meic_sim_audit.py`；exit=0 只表示此组无命中。
- `sim.sh build` 已在本机实际成功；离线浏览器 smoke 见 `verify_all` 的 `ui_offline`。

## 观测与动作契约

观测 `schema = meic_sim.observation.v2`，只含白名单字段，**不含** episode_id、场景种子、
文件名、裁判事件、未来帧、未观测库存。三种状态必须区分：

- `visible`：当前真的看见（可以是空）；
- `remembered`：之前见过且未过期，带 `evidence_age_s`；
- `unknown`：从未见过或过期，数值字段为 `null`（不是 0）。

动作契约（高层意图，不输出轮速）：

```text
{ intent: 'wait'|'load'|'build'|'placeBall'|'flip'|'stop',
  towerId?: number, confidence: 0..1, reason: string }
```

`build`/`flip` 的 `towerId` 会先经 `normalizeAction` 校验；非法意图/目标被拒绝并记录。
`benchmark.js` 在调用 `decide` 前先算观测哈希，并传入深度冻结副本；算法随机流用
`policy_seed`，不是母题 seed。

更多字段见 `Nuwa-R1/src/perception.js` 顶部与 `br_policy/policy.py` 顶部。

## Python 策略 / 公平 A/B

- `br_policy/policy_server.py` 一个进程跑一整局：`ready/version`、JSONL `reset`、`decide`；
  策略实例跨整局保持（不是每帧重新 reset）。stdout 只输出协议，策略 print 重定向到 stderr。
- `src/python_policy.js` 支持超时（杀进程/取消）、异常、进程退出、版本不匹配；结果进入
  失败记录/分母，不沿用旧结果。
- CLI：`--algo py:<name>`；`compareAlgorithmsAsync` 支持 `py:` 与 JS 策略混合或 A/A。
- 验收夹具：`acceptance_wait`（始终 wait 仍能接管）、`acceptance_memory`（第 2 次 decide 变
  动作）、`acceptance_timeout`、`acceptance_error`。
- 未接：网页下拉/受限本地服务、100 题配对统计与最差 3 题回放。

## 场地与机器人（唯一数据源）

- `config/field.yaml`：`web_v4` 与 `xml_field_baked` 两个命名剖面，**都**
  `status: inherited_unsanctioned`，不是 official/surveyed。`active: web_v4` 是显式仿真选择。
  `scripts/generate_field.py` 从 active profile 生成 `Nuwa-R1/src/field.generated.js` 与
  `nuwa_robotics/mujoco/nuwa_go2_field.xml` 地形几何（幂等）。
  原 XML 保存在 `nuwa_go2_field.xml_field_baked.xml` 仅对照。详见 [docs/FIELD_REVIEW.md](docs/FIELD_REVIEW.md)。
- `config/robot.profile.yaml` 的 active profile 是 **`br_nuwa_v4_zip`**，来自用户提供的
  `女娲补天-R1-V4.zip` → `Nuwa-R1/src/vehicle.js`：四舵轮 ±0.21 m、轮半径 0.054 m、
  base 约 0.606×0.588 m、升降 0.245–1.06 m、伸缩 0.065–0.586 m、双夹爪 0.10–0.175 m。
  Go2 四足 profile 已移除，不再进入任何 active 模型/验收入口。
- `robots/br_nuwa_v4.urdf` 由 `scripts/import_nuwa_v4_model.py` 生成（13 个关节：4 转向 +
  4 轮 + 升降 + 伸缩 + 双夹爪 + 固定 TCP；质量/惯量为仿真估算，`source: illustrative_from_vehicle_js`）。
  检查器：`.venv/bin/python -m physim.urdf_check --json`；来源与限制：
  [models/nuwa_r1_v4/PROVENANCE.md](models/nuwa_r1_v4/PROVENANCE.md)。
- 临时传感器外参在 `config/sensor_extrinsics.yaml`（用户 2026-12-27 授权 provisional）：
  IMU `[0,0,0.083]`，单前置 D455 optical `[0.300,0,0.180]`（x右/y下/z前），
  MID360 `[0.255,0,0.200]`；相机 640×480 / 848×480 两档，fx=fy=384，30 Hz。
  同一 YAML 驱动 URDF fixed sensor frames、MJCF camera/site 与 `physim/d455.py` RGB-D；
  `d455.py` 输出 RGB、metric depth(m)、valid mask，near .05/far 8.0。全部是 provisional，
  不是实测标定。
- 环境变量：`MEIC_LIVO_ROOT`、`MEIC_R9_DIR`、`MEIC_NUWA_ROOT`、`MEIC_PYTHON`、`MEIC_NODE`。
- 四舵轮坡道集成闭环使用 `meic_livo/ros/meic_livo/config/ramp.nuwa_v4.yaml`（按 zip 模型包络
  length/breadth/height = 0.66/0.62/0.65 m）；扫描原点在 body 上方 0.20 m 是临时仿真安装，
  不是实测外参。旧 `full_go2_field` 验收组已删除。

## 实现事实（与旧 README 不同、已修复）

- 虚拟 MCU：上下行序号独立；STOP→READY 上升沿；能力/零速 REQUEST/同号 RUNNING/EXECUTE/
  实际证据 `confirm()`/STOP→IDLE；100 ms 独立 tick 超时驻停；旧任务不复活。
- 坡道闭环：控制器 → `Link.issue` → 时间戳传输队列 → `CommandDecoder` → `VirtualMCU` →
  MCU 输出 → 四舵轮；控制器位姿来自轮编码器+IMU `ProprioceptiveOdometry`（不再 xpos+xmat）。
  真值仅用于物理完成证据/事后评测。seed 7 坡道 DONE、估计误差 0.0095 m。
- 场地高度：JS 与 MuJoCo 碰撞体同源；10136 点最大差 1.74 mm（阈值 5/10 mm）。
- 残局：时间来自逻辑帧（3..120 整数秒）；t07–t12 未实现明确失败；t01–t06 有触发证据；
  默认分叉 `lock_observation`，800/800 变体初始观测一致；`free` 模式允许可见变化。
- 指标：`localization/metrics.py` 比较轨迹向量（不是位移模长）；无数据/短轨迹/重叠不足失败。

## 已知边界与下一步（未通过项不藏在完成栏）

- **P07–P15 外部依赖 BLOCKED**：实车 URDF/mesh、D455/MID360/IMU 外参、R9 权重、ROS 2
  Humble、Nav2、真实机构（升降/夹爪/爬阶）、实车录包。
- 当前只有坡道段 `sim_closed_loop`，不是一局完整自主比赛。
- 合成观测的 ±120° 视场不能作为视觉性能；没有动态彩色地图/真实 LIDAR-LIVO。
- 未做：Nav2 每层 mask/代价地图/全故障矩阵、抓放/球物理闭环、训练/标注/复盘全链路。
- 先看 `docs/STATUS.md` 每阶段的“未完成/阻塞”和 `docs/ACCEPTANCE.json`。
