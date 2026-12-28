# BR 机构和坡道复测

## 模型来源

使用仓库保留的 `models/nuwa_r1_v4/vehicle.js`。其 SHA-256 与首次从《女娲补天-R1-V4.zip》导出的记录一致。四个转向关节、四个驱动轮、升降、伸缩、双夹爪与零位 TCP 保留。新增结构属于试制模型，参数见 `physim/br_mechanisms.py`。

| 改动 | URDF 和 MuJoCo |
| --- | --- |
| 翻盖手腕 | 在伸缩臂末端沿夹爪纵轴增加 ±π 关节。两侧夹爪和 TCP 都挂在腕部。闭夹、抬高、旋转、下降和释放由执行器控制 |
| 中置辅助轮 | 左右各一套竖直丝杆滑台和独立轮轴。滑台沿车体负 Z 伸出，轮沿自身 Y 轴转动，轮胎有碰撞和摩擦 |
| 仿真尺寸 | 中轮半间距 0.17 m、半径 0.10 m、行程上限 0.70 m。丝杆力、质量和轮胎摩擦用于仿真辨识，还需要实车数据 |

## 验收结果和边界

- `run_mechanism_evidence.py` 的塔帽台架在固定承台上使用 200 mm 刚体，直接记录夹爪双侧接触和塔帽翻转。结束时核对转向、释放、落高和停稳。抓取过程无 weld。
- 已删除综合爬阶执行器向底盘施加竖直力及运动中直接更新底盘位姿的路径。入口和上层接触台架均使用 `web_v4` 场地碰撞面。入口包含三个踏面和最后一次上交接平台，对应四个高程跃变。
- 上层训练路线与机构台架共用同一配置，入口边在 `(-0.85, -1.50, 0.60)`。实车启用标志保持关闭。
- 两处楼梯都在首级之前因俯仰超过限值停车。中轮接触和顶升有力学记录。验收要求每次上到高一层后四个原轮都测到垂向承载且机身停稳。任一处未完成时，`stairs_contact` 返回失败。定位初始轮组、实际重心和承重迁移仍需要校核。
- 模拟相机执行链从可见塔位与 RGB-D 获得目标高度，抓放使用关节伺服。评分读取仿真真值用于事后评价。默认仿真位姿与 B132 真实节点的接入和验收是独立事项。

## 坡道路径与真值轨迹

1. `terrain_plan.py` 在 `web_v4` 碰撞体射线生成的 2.5D 高程图上搜索。每个候选节点检查车身投影下的九处支撑，缺测格和高度突变格禁止经过。
2. `meic_livo` 根据已配置的坡道走廊执行中线跟踪。20 Hz 雷达射线按编码器和 IMU 估计注册，50 Hz 控制经 MEIC v2 执行。静态高程路径和局部中线路径都写入记录，可以和底盘实际轨迹并排查看。
3. 下坡规划暴露了旧斜板顶面偏移。调整生成器后，斜板实体与坡顶平台在配置的坡顶处相接。

```bash
python3 scripts/import_nuwa_v4_model.py --zip '/path/to/女娲补天-R1-V4.zip'
python3 -m physim.urdf_check
MUJOCO_GL=egl python3 scripts/run_mechanism_evidence.py \
  --require-stairs --output /tmp/meic_contact.json --video /tmp/meic_contact.mp4
MUJOCO_GL=egl python3 scripts/run_terrain_evidence.py --direction up --output /tmp/meic_up.json
MUJOCO_GL=egl python3 scripts/run_terrain_evidence.py --direction down --output /tmp/meic_down.json
```

Ubuntu 22.04 的 ROS 2 Humble 环境中，执行以下命令会打开 RViz2。回放主题使用 `/meic/recorded/`。连接正在运行的 ROS 图时，可在配置里启用 `/plan`、`/meic/route/path` 和 D455 图像。这样能区分高程规划、局部中线、Nav2 实际发布路径、估计轨迹和仿真物理轨迹。

```bash
source /opt/ros/humble/setup.bash
python3 scripts/replay_terrain_rviz.py /tmp/meic_up.json --rviz
```

## B132 采集入口

在已运行 B132 TensorRT 节点和对应 TF 的工作区，采集节点实际输出的 `EightTowerWorld` 并留存原始消息。按消息时间取 BR 位姿。几何配对只接受配置坐标系，未映射、过期或未复核的塔维持未知。旧备份的 `finished_reference` 不作为当前观察。

```bash
source /path/to/nvwa/install/setup.bash
python3 scripts/capture_b132_contract.py --use-sim-time \
  --topic /br/world/eight_towers --map-frame map --base-frame br_robot/base_link \
  --seconds 30 --output /tmp/meic_b132.jsonl
```

本次执行环境可跑 MuJoCo 和模拟 D455 像素测试。这里只有 Debian 13 的仿真环境，缺 ROS 2 Humble、RViz2 和 B132 TensorRT 引擎。因此交付 RViz 回放输入、真实观测采集命令和独立生成的轨迹图。

## 参考

- 主动顶升轮与俯仰稳定性：[Stability-guided autonomous stair climbing for open-riser stairs](https://doi.org/10.1016/j.mechatronics.2026.103581)。
- 带位姿不确定性的高程建图：[Robot-Centric Elevation Mapping With Uncertainty Estimates](https://doi.org/10.1142/9789814623353_0051)。
- Nav2 二维代价地图接口：[Nav2 Costmap 2D](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/costmap_2d/)。
