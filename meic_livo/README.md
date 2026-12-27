# meic_livo

女娲补天主赛 BR 上位机框架。当前硬件为 **MID360 + 一台前置 D455**，目标环境为 Ubuntu 22.04 / ROS 2 Humble。BR 使用自己的传感器和执行反馈，在比赛期间维护彩色分层俯视地图，选取交接、观测塔况或建塔任务。

```mermaid
flowchart LR
    lidar["MID360 / IMU"] --> lio["雷达里程计"]
    lio --> map["彩色分层俯视图"]
    cam["前置 D455"] --> map
    map --> policy["任务模型"]
    policy --> nav["Nav2"]
    nav --> uart["MEIC v2 串口"]
    routes["YAML 跨层任务"] --> nav
    routes --> terrain["中线及地面支撑校验"]
    lio --> terrain
    terrain --> uart
    nav --> local["到位后精对准"]
    cam --> local
    local --> uart
    uart --> policy
```

| 功能 | 接口 |
|---|---|
| 里程计输入 | 注册后、运动补偿的单帧 `PointCloud2`，以及该点云坐标系、`base_link`、相机光学帧到 `map` 的 TF |
| D455 输入 | `/camera/front/color/image_raw`、同路 `CameraInfo`、对齐到 RGB 的深度 |
| 俯视图 | `/meic/bev` 是模型输入，`/meic/bev_preview` 是按高度横向拼接的 RGB 图，`/meic/front_projection` 可查看前相机投影落点 |
| 采集 | `/meic/capture_sample` 服务。采集脚本按 S 存当前样本 |
| 决策 | 示范标注训练的 NumPy MLP，输出目标动作的得分，结果可从 `/meic/decision` 查看 |
| 导航 | 调用 `/navigate_to_pose`，到达场地文件中配置的交接位或塔前观测位；底盘速度默认从 `/cmd_vel` 送串口 |
| 自动跨层 | [路线配置](docs/ROUTES.md)控制平地接近、坡道和三级阶梯选路、L1 与 L2 直坎、落地复核。状态见 `/meic/route/status` |
| 串口 | [MEIC v2](docs/SERIAL.md) 下行 22 字节，车体 XY、动作码、控制位、任务号和序号。上行 27 字节，含回执、能力位、故障码。附 [C99 解包示例](firmware/meic_v2.h) |
| 2.5D 上下坡 | 独立的 `ramp.launch.py` 使用实测坡口、注册点云和六自由度 TF，负责从入口对正到驶离坡面的单次通行，附 MuJoCo 闭环测试 |
| 交接和建塔 | 进入近场阶段后从 `/meic/control` 发布任务号，已有 RGB-D 检测节点发布 `/meic/alignment`；MCU 状态回到 `/meic/robot_state` |

## 1. 构建

```bash
git clone https://github.com/haotongyu38-commits/meic_livo.git
cd meic_livo
source /opt/ros/humble/setup.bash
rosdep install --from-paths ros --ignore-src -r -y
colcon build --base-paths ros --symlink-install
source install/setup.bash
```

实车另外启动已安装的 Livox 驱动、RealSense ROS 2 驱动、里程计和 Nav2。仓库提供建图、训练和串口，接入你已有的定位、避障和 RGB-D 精对准。精对准节点与 STM32 固件的接口见第 4 节和 [SERIAL.md](docs/SERIAL.md)。

## 2. 一键可视化调试

在 Ubuntu 桌面 source 工作区后，直接打开 **D455、RViz2 和 MEIC BR Debug**：

```bash
ros2 launch meic_livo debug.launch.py
```

实车先启动 MID360 和雷达里程计。用自己的场地和参数时执行：

```bash
ros2 launch meic_livo debug.launch.py \
  params:="$PWD/meic.local.yaml" field:="$PWD/field.local.yaml" \
  manual_tf:=true dataset_dir:="$PWD/datasets/match_01"
```

临时测试可以插一台 D455 直接启动。需要绑定相机时追加 `camera_serial:=实际序列号`。已有相机节点或要回放 bag 时加 `start_camera:=false`，并让参数文件的话题指向已有数据。也可以传 `rviz_config:=绝对路径` 使用自己的 RViz 配置。

**MEIC BR Debug** 窗口显示 D455 原图、雷达投影、带尺度与目标标记的彩色俯视图。能配对时，原图和投影使用同一帧。投影里的青点通过筛选，橙点因遮挡或深度不一致等条件被拒绝。顶部显示输入、场地 TF 和 BR 状态。RViz 同时显示注册点云、场地网格和 TF，按需勾选 `Nav2 plan` 或 `BEV layers`。

| 鼠标或键盘 | 操作 |
|---|---|
| 点击高度层按钮，或按 `[` / `]`、`A` | 切换高度层或回到合成俯视图 |
| `M` | 原图在实时 RGB 和投影同曝光帧之间切换 |
| `S` 或 **Capture** | 保存当前样本，需要 `dataset_dir` 和有效的 BR 状态 |
| 点击起点名或按 `K` | 在 YAML 中定义的起点之间切换 |
| `C` 或 **Set start TF** | 在车停稳后锁定选定起点，需要 `manual_tf:=true` |
| `Q` | 关掉调试窗口，RViz 和采集仍在运行 |
| 终端 `Ctrl+C` | 停止本次调试 launch |

调试 launch 关闭自主执行和串口输出。要采真实下位机状态，可另开串口节点。没有下位机时可参考 [DATASET.md](docs/DATASET.md) 的手动状态脚本。桌面窗口可用系统分屏并排摆放。无图形显示时可加 `viewer:=false rviz:=false`。

默认请求 D455 RGB 和深度均为 `640x480x30`，窗口目标刷新率 30 Hz，BEV 默认 10 Hz。实车收到的帧率和配对偏差会显示在窗口顶部。调试 launch 的 `rgb_profile`、`depth_profile` 和 `viewer_hz` 可以覆盖这些值。旧版 RealSense ROS 若使用不同的 profile 参数名，可先独立启动驱动，再传 `start_camera:=false`。

在实车或合成演示里可以运行 `python3 scripts/check_sync.py` 记录 20 秒速率、配对偏差和队列掉帧。已有自己的 `meic.local.yaml` 时，请把里面旧的 `publish_hz: 3.0` 和 `rgb_slop_s: 0.06` 更新成新版模板值，否则旧参数仍会覆盖新版默认值。更多验收步骤见 [传感器时序与比赛地形](docs/TIMING_TERRAIN.md)。

### 无硬件预览

```bash
ros2 launch meic_livo debug.launch.py demo:=true dataset_dir:="$PWD/datasets/demo"
```

这一条启动合成 RGB-D、点云、TF 和 BR 状态。看到两座合成塔后，可以直接按 `S` 验证采集。也可以加 `manual_tf:=true`，在调试窗口选择 `start_a` 并按 `C`，验证从起点校准到地图可见的流程。

### 在 YAML 里选择跨层路线

先看 [路线配置、阶梯几何和实测步骤](docs/ROUTES.md)。以下命令默认打开只读预览，不发目标或串口命令。单段调试可用 `stairs.launch.py section:=entry` 或 `section:=upper`。

```bash
mkdir -p local
cp -n ros/meic_livo/config/{routes,ramp,stairs}.example.yaml local/
cp -n ros/meic_livo/config/meic.yaml local/meic.yaml
ros2 launch meic_livo traverse.launch.py route:="$PWD/local/routes.example.yaml"
# 另一终端
ros2 topic echo /meic/route/status
```

在 [routes.example.yaml](ros/meic_livo/config/routes.example.yaml) 的本地副本修改 `policy`。坡道优先用 `ramp_first`，阶梯优先用 `stairs_first`，固定坡上阶下用 `ramp_up_stairs_down`，固定阶上坡下用 `stairs_up_ramp_down`。优先模式仅在对正前允许换路。固定模式遇阻停车。

默认 `profile: match` 和 `itinerary: [entry_up]`。训练往返可指定 `profile: training` 和 `itinerary: [entry_up, upper_up, upper_down, entry_down]`。按 V4 §4.3.2，比赛任务禁止进入 L1 后自主返回地面。L1 与 L2 之间按 300 mm 直坎处理。下位机负责机构动作。实际通行需要测量和验证，不能直接启用示例参数。

专用 `traverse` 负责连续跨层任务，Nav2 只管平地接近，完成后停住。它与 `bringup` 的选塔执行器各自使用独立的控制流程，不能同时占用 UART。仿真记录见 [坡道 55 项](sim/ramp_results.csv)、[阶梯 27 项](sim/stairs_results.csv)、[选路 12 项](sim/mission_results.csv)。阶梯机构和 Nav2 平地到达事件使用模拟输入。

### 单独调试 2.5D 坡道

先看 [坡道配置与仿真](docs/RAMP.md) 和 [逐次结果](sim/ramp_results.csv)。坡道入口前约 0.5 m 接管，原地对正、沿中线限速、核实车尾完全到平台后停车。坡中没有接管 Nav2 的绕障、恢复旋转或倒车动作。默认比赛方向为上坡，下坡仅供训练。

```bash
# 已有 /cloud_registered、map 到 base_link 的 6D TF。先使用实测参数，默认只显示，不开串口。
cp -n ros/meic_livo/config/ramp.example.yaml ramp.local.yaml
ros2 launch meic_livo ramp.launch.py route:="$PWD/ramp.local.yaml"
ros2 topic echo /meic/ramp/status
```

先在本机跑物理仿真不需要 ROS 或硬件。示例车外廓 620 × 540 mm，使用向下覆盖坡面的模拟点云和主动驻坡。水平正装雷达的近场盲区可能使车无法起步。实车必须验证坡面覆盖、负载与驻坡能力。普通 `bringup.launch.py` 的 Nav2 任务没有自动切换到坡道模式。

## 3. 接实车

1. 用 `rs-enumerate-devices` 查前相机序列号，执行 `bash scripts/start_d455.sh <序列号>`。如果已经启动同一台 D455，复用已有实例，在参数文件改成原有话题。
2. 复制 `ros/meic_livo/config/meic.yaml` 为本地参数，填上里程计的点云话题与场地边界。保持雷达和相机时间戳在同一时间基准。照 [DATASET.md](docs/DATASET.md) 检查实车标定和 FAST-LIVO2 接入。
3. 复制 `ros/meic_livo/config/field.example.yaml` 为 `field.local.yaml`，用同一场地坐标系填写目标 ID 和实际停靠观测位 `[x_m, y_m, yaw_rad]`。模板坐标是占位值。实地核对坐标后将 `surveyed` 设为 `true`。
4. 启动项目，先检查彩色地图：

```bash
ros2 launch meic_livo bringup.launch.py \
  params:="$PWD/meic.local.yaml" field:="$PWD/field.local.yaml" \
  dataset_dir:="$PWD/datasets/match_01"
```

`map` 是与 Nav2 一致的场地坐标系。场地固定原点、朝向和地面 Z 在不同对局间要一致。开局即可逐帧累积，颜色来自 D455，几何主要来自 MID360。默认把几何保持 8 秒、颜色保持 4 秒。到期单元恢复为无当前占用证据。D455 有效深度看到旧点后方时，可以提前撤销旧记录。俯视图里黑色表示缺少有效证据，灰色表示有近期雷达几何但颜色缺失。底盘避障仍使用 Nav2 自己的代价地图。

### 手动锁定场地 TF

可以在开局前把 BR 放到指定起点，再由程序计算场地坐标和里程计坐标之间的偏移。将 `field.local.yaml` 的 `anchors` 改成地面标记对应的实测 `base_link` 位姿。四个数依次是 `x、y、z、yaw`，单位是 m、rad。yaw=0 表示车头朝场地 +X，朝 +Y 为逆时针。模板里的两个起点只是示例。

确认车体里程计已持续发布 `camera_init → … → base_link`，底盘静止并朝向地面标线。默认里程计根帧为 FAST-LIVO2 的 `camera_init`，其它 LIO 若使用 `odom`，把 `meic.local.yaml` 中 `manual_tf.ros__parameters.odom_frame` 改为 `odom`。手动校准负责发布这条场地 TF，启动前关闭对同一里程计根帧发布场地 TF 的其它节点。

```bash
# 终端 1
ros2 launch meic_livo bringup.launch.py \
  params:="$PWD/meic.local.yaml" field:="$PWD/field.local.yaml" manual_tf:=true

# 终端 2。停车至少一秒再指定起点
bash scripts/calibrate_tf.sh start_a
ros2 run tf2_ros tf2_echo map base_link
```

核对 `map → base_link` 的位置和朝向与起点一致，再开始导航和录包。校准节点在本次启动只接受一次起点。需要重新摆车时，先停底盘，停止导航与采集，再重启建图和手动校准节点。回放使用 bag 中原来记录的 `/tf_static`。这项校准只确定全场原点、偏航和高度偏移。相机与雷达的安装外参仍按标定值发布。

## 4. 接导航、近场识别和串口

### 上位机的执行流程

- `acquire:handoff` 导航到交接区，到了以后打开该任务的近场控制许可。
- `build:tower_a` 持矿时导航到该塔的观测位，到了以后进入放置的近场阶段。
- `inspect:tower_a` 只前往观测位，D455 继续更新俯视图。到达后有一个短间隔供地图更新，然后重新选任务。
- `wait` 表示本轮不发新任务。定位、点云和反馈时间戳过旧时，执行器撤销许可，串口回待机。普通平地任务限速默认 0.6 m/s，原地转向用独立动作码。

### 接已有 D455 检测

检测节点订阅 `/meic/control`。收到 `mode=2` 时，用 `action=1` 对交接矿，用 `action=2` 对放置位，`target` 选对应场地目标。把当前帧的三维偏差变换到 `gripper_link`，计算目标相对于期望对准位置的前、左、上和偏航残差。只有目标确认有效时才发 `meic_livo_msgs/msg/Alignment` 到 `/meic/alignment`：

| 字段 | 填写 |
|---|---|
| `header.stamp` / `header.frame_id` | 原始 RGB-D 观测时间 / `gripper_link` |
| `task_id` | 复制当前 `/meic/control` 任务 ID |
| `forward_m, left_m, up_m, yaw_rad` | 夹具坐标系对准残差，单位 m、rad |

塔或矿丢失时暂停发布有效残差，不能把失测填成零误差。MEIC v2 在上位机把平面残差换算成限速 XY，要求夹具前、左方向与车体平行。高度残差超过 30 mm 或偏航超过 0.05 rad 会停车等待。平面误差在 15 mm 内连续三张不同时间戳的有效观测后，才以零速请求抓放。下位机执行夹具并回报持矿与结果。Nav2 输出接到参数指定的速度话题，确认该端口只接你打算交给这个 UART 桥的速度源。

### 启用方式

先用 [SERIAL.md](docs/SERIAL.md) 给的虚拟下位机测试，之后用 `serial:=true` 开真实串口。模型训练好以后，先只传 `model:=...`，观察 `/meic/decision` 的结果。实车确认场地坐标、设备、导航、近场反馈和停机后，再同时传：

```bash
ros2 launch meic_livo bringup.launch.py \
  params:="$PWD/meic.local.yaml" field:="$PWD/field.local.yaml" \
  model:="$PWD/models/br_v1.npz" serial:=true execute:=true
```

`execute` 和 `serial` 默认关闭。串口已切换到 MEIC v2，旧固件不兼容。两端升级并重编消息包后先跑虚拟串口。模型权重由本队采集示范后生成。

## 5. 采集、训练和测试

完整教程见 [DATASET.md](docs/DATASET.md)。需要本地验证几何、数据训练和 UART 编码时：

```bash
PYTHONPATH=ros/meic_livo python3 -m unittest discover -s tests -v
```
