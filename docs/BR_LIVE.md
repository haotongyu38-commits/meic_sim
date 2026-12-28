# 同时打开 BR 仿真与 RViz

在仓库根目录运行。使用 Ubuntu 22.04、ROS 2 Humble 桌面版，Python 须可同时导入 rclpy、sensor_msgs_py、tkinter、PIL.ImageTk、mujoco、numpy 和 yaml。仿真依赖沿用 [BR_STREAM](BR_STREAM.md)。系统包 python3-tk、python3-pil.imagetk 和 fonts-noto-cjk 提供窗口与中文字体。缺少 livox_ros_driver2 时仍能显示坡道扫描，关闭原始 CustomMsg 输出。

```bash
source /opt/ros/humble/setup.bash
ros2 launch ./scripts/br_live.launch.py
```

默认使用独立仿真域 99，可通过 BR_SIM_DOMAIN 覆盖。保持该域与实车隔离，不要同时运行另一个 /clock。无需预先录包。场景加载后停在 50 ms，按空格开始。两窗共用仿真时间，实际播放速度取决于显卡与 CPU。此入口不打开串口。

| 操作 | 效果 |
|---|---|
| 空格 | 暂停、继续。暂停期间不推进物理、传感器和仿真时间 |
| N | 前进 50 ms，即 20 个物理步、1 个雷达周期 |
| V | 跟车、车顶、全场视角循环 |
| 左转、右转、拉近、拉远 | 只改变观察视角 |
| S | 保存当前仿真面板 PNG 到工作目录 |
| Esc | 关闭仿真及本次启动的 RViz |

下坡、初始偏差复现、独立仿真和离屏截图可分别运行以下命令。偏移单位米，朝向单位弧度。偏差过大时允许控制器拒绝通行。

```bash
ros2 launch ./scripts/br_live.launch.py direction:=down
ros2 launch ./scripts/br_live.launch.py offset:=0.045 yaw:=0.045
python3 scripts/live_br.py --sim-only
MUJOCO_GL=egl python3 scripts/live_br.py --snapshot dashboard.png --seconds 7
```

短截图试验到达时限会以 TIMEOUT 和返回码 2 结束。面板显示控制阶段、MCU 速度输出、实际车速、ACK、机构位置和控制器计算的侧向安全余量。中线偏移使用轮速与 IMU 估计。右侧显示同一 BR 的 D455 和近似激光扫描。

## RViz 图层

| 图层 | 来源 |
|---|---|
| 蓝色宽线 | 静态碰撞地形采样得到的 2.5D A* 参考路径 |
| 绿色细线 | meic_livo Ramp 控制器使用的配置中线 |
| 紫色 | 轮速与 IMU 积分的底盘中心轨迹 |
| 橙色 | 仅在隔离裁判模式 judge:=true 发布底盘真值，禁止向决策算法开放 |
| 黄色 | 外部 Nav2 的 /plan，没有真实消息时为空 |
| 地形与扫描 | 静态高程样本和轮速 IMU 配准的坡道专用扫描 |

底盘中心与地面路径存在约 12 cm 高度差。重合时可在 Displays 中单独关闭图层。专用扫描与面板右下方的模拟 MID360 采样不同。RViz 固定坐标系为 map，外部 Nav2 若使用其他坐标系须自行提供已校准 TF。这个入口运行坡道段，不启动平地 Nav2、B132、FAST-LIVO 或爬阶动作。不要据此认定这些模块已通过闭环验收。

## 入口回正与障碍物复现

在仿真面板右上角查看控制器的八条横向地面采样带，车头朝上。绿色代表重复观测到支撑，黄色代表缺失或已过期，红色代表检测到落差或高于地面的障碍。图层只覆盖本周期检查区域，绿色格子不能替代侧向余量、姿态、刹车和定位检查。RViz 使用 /meic/debug/support。未知或危险格以标称坡面高度绘制，绿色格使用观测高度。

启动固定障碍场景，按空格开始。350 mm 固定方块放在距坡口 0.85 m 的坡道中线上。上下坡测试都要求车先运动，再因 step_drop_obstacle 停住且全程无碰撞。该场景没有验证移动对手突然横穿。

```bash
ros2 launch ./scripts/br_live.launch.py block:=true
ros2 launch ./scripts/br_live.launch.py block:=true direction:=down
python3 scripts/live_br.py --sim-only --block
python3 scripts/check_ramp_entry.py --full --seed 7
```

[完整场景的 16 组结果](ramp_entry_results.json)包括标准起点、左右 45 mm 搭配正负 0.045 rad 角度、左右 60 mm 搭配同向 0.08 rad 角度及固定障碍。前两类要求完成，第三类要求在准备区拒绝进入。passed 表示符合该场景的预期，实际控制结果见 outcome。观察车体中心在坡段内的最大横向偏差看 max_on_grade_error_m。min_box_edge_gap_m 来自按仿真姿态投影的配置包络，min_controller_margin_m 还计入预估制动和定位误差。数值只适用于当前模拟车体、临时外参和静态赛场。

对正仅在车体含制动预留仍位于平地时使用有方向的横移与转角预测。进入 TRACK 后沿用原来的保守检查。中途关闭窗口返回 130，结束后关闭保留 DONE 的 0 或故障、超时的 2。故障后重新启动一局，不自动恢复运动。
