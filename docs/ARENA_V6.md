# 女娲补天 · 场馆与爬阶回放

解压后用支持 WebGL 2 的桌面浏览器打开 Nuwa_BR_V6.html。页面内嵌模型与轨迹，断网可用。无需 ROS、NVIDIA 驱动或 npm 即可查看。手机文件预览可能禁用脚本。

1. 主场馆保留原赛场、看台、坡道、阶梯、十个塔位、红蓝四车、塔基、塔顶和五色石。点「残局」或按 N，设置剩余秒数、阵营、难度和模板，点「随机生成」。每次打开会换种子，手填 42、25 秒、红方、normal、通用可复现示例。工具箱还能编辑塔况、存档和对比策略。
2. 点「爬阶回放」，选择入口连续阶梯或二层至三层。切换全场／跟车，拖动时间轴逐帧查看，鼠标旋转和缩放。数字是左前、右前、左后四组载荷超过 5 N 的小轮数。停稳标记取自仿真验收时刻。返回比赛后原局暂停保留。
3. 主比赛继续使用原网页逻辑和原车。回放中的红方 BR 使用 V5 URDF 在 MuJoCo 计算的连杆位姿，每 40 ms 抽一帧。仅回放临时隐藏通道内可能重叠的其他对象，不会改写比赛。道具与其他车辆没有参与这两次动力学求解。不能以此证明车辆能避开随机障碍。

## 从源码生成

使用 Node.js 22、Python 3.10 或更高版本。Python 环境需安装 mujoco==3.14.0、numpy、PyYAML 和 Pillow。运行以下命令会在当前目录生成新的网页。

```bash
(cd Nuwa-R1 && npm ci && node build-offline.mjs)
python3 scripts/export_arena_replay.py arena_new.html
(cd Nuwa-R1 && node --test tests/*.test.mjs)
(cd Nuwa-R1 && CHROME=/usr/bin/chromium node tests/arena6.mjs ../arena_new.html)
```

## ROS 2 与视觉

另一个入口是原坡道调试程序。Ubuntu 22.04 上按 docs/BR_LIVE.md 准备 ROS 2 Humble、RViz2 和 Python 环境。网页与坡道程序没有共享时钟或比赛状态。B132 权重、Livox 消息包、GPU 驱动和 ROS 运行环境须分别配置，压缩包不含这些外部依赖。机器人 URDF 和网页网格已包含。

```bash
source /opt/ros/humble/setup.bash
ros2 launch ./scripts/br_live.launch.py
```

无桌面时可单独检查坡道渲染。该截图不含 RViz。爬阶统计和 B132 观测接口见 docs/TRISTAR.md。
```bash
MUJOCO_GL=egl python3 scripts/live_br.py --sim-only --snapshot ramp.png
```

### 无窗口 ROS 2 收发测试

在已加载 Humble 且可导入上述依赖的环境执行以下命令。
```bash
MUJOCO_GL=egl python3 scripts/test_arena_ros.py
```
仿真 0.5 秒，检查同一进程中实际订阅到的十类消息。默认域 99，测试包括单独的裁判轨迹。A* 使用已知场地碰撞几何构建地形作对照，控制仍跟踪预设中线。测试不验证跨进程通信、RViz 窗口、Livox CustomMsg 或 GPU 推理。离屏坡道截图见 BR_ramp.png，使用仓库原坡道车，与三星轮回放分开。完整坡道基准用时 20.263 秒，未达到五秒目标。
