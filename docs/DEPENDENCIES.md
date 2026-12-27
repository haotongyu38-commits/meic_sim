# meic_sim 依赖与复现说明

> **2026-12-27 当前有效入口**：先读 [STATUS.md](STATUS.md) 与 [BASELINE.md](BASELINE.md)。
> 本文下面后半部分是旧轮次记录，其中 `/data/workspace/...` 是历史机器路径；本轮所有脚本已改为
> 仓库相对路径/环境变量。推荐实际运行：
>
> ```bash
> ./scripts/sim.sh doctor
> ./scripts/sim.sh test
> ./scripts/sim.sh verify --run-id next-verify
> ./scripts/sim.sh audit --seeds 100
> ```
>
> 本机自动定位 Node（DSH runtime/Electron、nvm、系统 node）。Python 用 `$MEIC_PYTHON` →
> `.venv/bin/python` → `python3`；验收 venv 含 `mujoco==3.14.0 numpy<2.5 PyYAML Pillow`。
> 不随仓库分发的资产通过显式变量接入：`MEIC_LIVO_ROOT`、`MEIC_R9_DIR`、`MEIC_NUWA_ROOT`。
> 视场/Nav2/FAST-LIVO/实车 URDF 的缺失项在本机是 BLOCKED，不是通过。

---

本仓库已把「所有要用的代码」打包进来，可直接看源码。重型第三方资产（网格/模型/编译产物）
不随仓库分发，按下面路径获取后即可复现。

## 已打进本仓库的内容

| 目录 | 说明 |
|---|---|
| `Nuwa-R1/` | 压缩包（女娲补天-R1-V4.zip）里的残局/策略/基准逻辑层（three.js Web 仿真） |
| `br_policy/` | BR 决策策略重导入框架（`BasePolicy` 自动发现） |
| `physim/` | 四舵轮底盘、MEIC v2 串口 MCU、全场地、单进程闭环、`run_*.sh` |
| `vision/` | R9 三模型 YOLO（检测/分割/姿态） |
| `localization/` | KISS-ICP 测试、FAST-LIVO 漂移量化 |
| `config/` | RViz2 配置（FAST-LIVO 可视化） |
| `meic_livo/` | **BR 上位机包全量源码**（四舵轮控制、坡道/阶梯/路线 2.5D 导航、决策、MEIC v2 协议；含 `sim/view_ramp.py` 可视化） |
| `nuwa_robotics/` | 本仓库直接引用的 3 个文件（仿真器 / 场地 XML / ROS2 桥） |
| `fastlivo/` | FAST-LIVO 的 config（mid_360.yaml、camera_pinhole_usr.yaml）+ 编译说明 |

## 需另外获取的重型资产（不随仓库分发）

### 1. nuwa_robotics 完整仓库（~13 GB）
`nuwa_robotics/` 只打包了 3 个被 meic_sim 直接调用的文件。完整仓库（含 Go2 网格、third_party、
训练策略、livox 消息）从你自己的仓库取：

```bash
git clone git@github.com:haotongyu38-commits/nuwa_robotics.git /data/workspace/nuwa_robotics
# 用本仓库的 3 个文件覆盖（含 BR 原生 MID360 / 桥 BR livox / fovy=52 等改动）：
cp nuwa_robotics/mujoco/nuwa_simulator.py   /data/workspace/nuwa_robotics/mujoco/
cp nuwa_robotics/mujoco/nuwa_go2_field.xml  /data/workspace/nuwa_robotics/mujoco/
cp nuwa_robotics/ros2/nuwa_gazebo/scripts/mujoco_ros_bridge.py \
   /data/workspace/nuwa_robotics/ros2/nuwa_gazebo/scripts/
# 关键：桥必须同步到 install 副本（colcon 是复制不是符号链接）
cp /data/workspace/nuwa_robotics/ros2/nuwa_gazebo/scripts/mujoco_ros_bridge.py \
   /data/workspace/nuwa_robotics/ros2/install/lib/nuwa_gazebo/mujoco_ros_bridge.py
```

仿真器 `nuwa_simulator.py` 依赖：
- `mujoco` 3.14、`numpy`、`PIL`、`onnxruntime`、`mujoco_lidar`（见下）
- Go2 策略 onnx：`REFERENCE_POLICY = /home/yht/ROBOCON2026/src/robots/onnx/go2_policy.onnx`
  （`nuwa_robotics` 的 third_party 里也有，把 `nuwa_simulator.py` 里的 `REFERENCE_POLICY`
  路径指到实际位置即可）

### 2. mujoco-lidar（原生 MID360 非重复扫描）
```bash
pip3 install --user --no-deps mujoco-lidar==0.3.5
# 或先 pip3 download --no-deps 再离线装（taichi/warp 依赖很重，跳过即可）
```

### 3. ROS2 Humble + 三个 workspace
```bash
# 1) livox_ros_driver2 / Point-LIO（提供 CustomMsg 消息 + 实车定位）
git clone <你的 pb2025_nvwa_ws> /data/workspace/pb2025_nvwa_ws
cd /data/workspace/pb2025_nvwa_ws && colcon build

# 2) nuwa_robotics 的 ROS2 包（mujoco_ros_bridge 所在包）
cd /data/workspace/nuwa_robotics/ros2 && colcon build

# 3) FAST-LIVO（相机-雷达-惯性融合），见 fastlivo/BUILD_NOTES.md
```

### 4. FAST-LIVO 源码 + Sophus
配置在 `fastlivo/config/`，编译步骤在 `fastlivo/BUILD_NOTES.md`。
源码来源（gitee 镜像，github 可能不通）：
- 核心：`gitee.com/evo-matrix_robotics/fastlivo2`
- vikit：`gitee.com/codepool_admin/FAST-LIVO2-RTK-ROS2` 的 `thirdparty/vikit_common` + `vikit_ros`
- Sophus：新版模板化 Sophus，装到 `~/sophus_install`

## 运行入口（复现顺序）

```bash
source /opt/ros/humble/setup.bash
source /data/workspace/pb2025_nvwa_ws/install/setup.bash
source /data/workspace/nuwa_robotics/ros2/install/setup.bash
source /data/workspace/fastlivo_ws/install/setup.bash
export ROS_DOMAIN_ID=99 NUWA_HEADLESS=1 NUWA_NATIVE_LIDAR=1

cd /data/workspace/meic_sim
./scripts/verify_all.sh                        # 全链路核验（逻辑+物理+视觉+定位+meic_livo）
physim/scripts/run_fastlivo_drift.sh           # FAST-LIVO 漂移量化
physim/scripts/run_fastlivo_viz.sh             # MuJoCo + RViz2 可视化（需要 DISPLAY）
```

详细使用见 `docs/测试与使用指南.md`，历史排查见 `docs/STATUS.md`。
