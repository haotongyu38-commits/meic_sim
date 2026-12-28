# V4 单前置相机试验

从仓库根目录运行。保留 MuJoCo 和 Nuwa 场景，四车加载，其他车没有运行对手策略。红方从坡前摆车位起步，控制器是 meic_livo Ramp、轮速和 IMU 估计、专用地形射线与 V2 虚拟下位机。以下录制器是观测旁路。新增雷达没有接管控制。平地 Nav2 寻路、B132、FAST-LIVO 定位和全场比赛需要另行验收。

## 录制和逐帧检查

使用 Python 3.10+、mujoco==3.14.0、numpy、PyYAML。无显示器且支持 EGL 时可 export MUJOCO_GL=egl。每次使用新目录。

```bash
python3 scripts/record_br.py trial_up --seconds 35 --direction up --seed 7
python3 scripts/replay_br.py trial_up
python3 scripts/preview_br.py trial_up trial_up.mp4
```

录像另需 ffmpeg、Pillow、DejaVu Sans。下坡改用 --direction down 和不同目录。短采样默认 1 秒，控制未完成会返回 2，保留已采样文件。审计检查时序、数量和数组格式，单独报告控制结果。不要用审计退出码判断是否通过上坡。

- run.json 记录起始条件、传感器配置、仿真耗时和控制结果。frames.jsonl 按交付顺序索引 NPZ。算法仅接收传感器内容。成绩文件不应给算法进程读取。
- 400 Hz 物理步，RGB、深度和内参同刻，848×480，RGB8，深度 uint16 毫米，0 无效，K 为 fx fy cx cy。30 Hz 取首个到期物理步，间隔 32.5 或 35 ms。IMU 200 Hz，角速度 rad/s，加速度 m/s²。
- 20 Hz 点云每包合并 20 个物理步的局部系射线，每步 256 条。stamp_ns 是首批时刻，offset_ns 为逐点相对时间，received_ns 是包完成时刻。没有在同一物理步内虚构时间差。近似扫描分布、固定反射率和线号，缺少真实噪声和内部扫描标定。仿真频率不代表墙钟性能。
- BEV 采用 224×224、5 cm、起点 (-5.6,-5.6)，六层覆盖 [0.04,2.10) m。旧 160×200 模型与新 grid_id 不兼容。按新参数重建训练和验证集并重新训练。传感器 NPZ 还没有决策动作标签，不能直接投入策略训练。

## ROS 2 Humble 回放

先加载 Humble、livox_ros_driver2 和 fast_livo 工作区。使用单独仿真域，确认该域没有实车驱动或第二个时钟源。

```bash
source /opt/ros/humble/setup.bash
bash scripts/debug_br.sh trial_up 0.25
```

默认域 99，可用 BR_SIM_DOMAIN 修改。先审计，再生成仿真专用 YAML，启动 fastlivo_mapping、RViz 和回放。实时旁路可在录制命令后加 --ros，单独启动订阅端。回放倍率为目标上限，CPU 不足时会更慢。订阅端启用 use_sim_time。话题为 /clock、/livox/lidar、/livox/imu、/camera/front/color/image_raw、/camera/front/color/camera_info 和 /camera/front/aligned_depth_to_color/image_raw。未发布真值 TF。相机光学帧、imu_link 和 mid360_link 固定安装位来自 V4 URDF。

检查 /cloud_registered 和 /path 的实际 frame_id，RViz 默认 camera_init。/plan 仅在另行启动 Nav2、建立 map 变换并下发导航目标后才有数据。新生成的 FAST-LIVO 参数不能用于实车。B132 需另启模型并重映射输入，核验 map 到 base_link 后可用 scripts/capture_b132_contract.py --base-frame base_link --use-sim-time --output b132.jsonl 采集识别结果。此环境未运行 ROS、TensorRT 或 RViz。

## 机构与串口

config/br_tools.yaml 绑定 URDF 中的 TCP 和活动关节。1 号共用夹爪，物料 1 大块、2 塔顶、3 球。只有槽 0 直接夹持，翻转用途仅标注塔顶。配置声明不代表各类抓取或爬阶已成功。

仿真可选 physim.tool_mcu.ToolMCU 与 tool_wire。专用端点要求所有控制帧含扩展字段。V2 类型 0x02，MEIC + 小端 BBHH（版本 2、类型、负载长度 13、序号）+ IhhBBBBB（任务、vx/vy 毫米每秒、动作、控制位、物料、机构、槽位）+ CRC16 CCITT-FALSE（不含 MEIC），共 25 字节，无帧尾。反馈沿用 0x81。非取放任务末三项为零。先两次 STOP，再 REQUEST、RUNNING、EXECUTE、外部物理反馈、STOP。故障 7 表示机构选择不合法或中途变化，8 表示持有物不匹配。原 V2 类型 0x01、实车 C 固件和默认控制链保持原状。扩展端点只提供选型和任务握手，尚未驱动整场自动抓取。
