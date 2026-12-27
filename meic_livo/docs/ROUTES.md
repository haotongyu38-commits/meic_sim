# BR 跨层导航与阶梯联调

`traverse.launch.py` 执行一条预先配置的跨层任务。BR 根据本机 TF、实时点云、Nav2 结果和本机下位机回包选路，无需 TR 指令。每段先在平地导航到入口，再沿测量中线通过，检查落地并停车。所有段执行完保持停车。这个入口独占 UART，暂时没有和选塔模型自动交接。

## 1. 设置路线

先按 [README](../README.md) 构建并 source。在仓库根目录复制模板，文件名保持不变，配置中的相对路径以路线文件所在目录为准。

```bash
mkdir -p local
cp -n ros/meic_livo/config/{routes,ramp,stairs}.example.yaml local/
cp -n ros/meic_livo/config/meic.yaml local/meic.yaml
ros2 launch meic_livo traverse.launch.py route:="$PWD/local/routes.example.yaml"
# 另一终端
ros2 topic echo /meic/route/status
```

默认 `execute:=false` 只预览首选路线与候选列表，不打开串口、不向 Nav2 发目标。已有调试窗口可以加 `rviz:=false`。RViz 的绿色 Terrain centreline 是当前地形中心线，地图坐标下的起步点在 `/meic/route/staging`，带高程折线在 `/meic/route/path`。不要把阶梯折线直接交给平面规划器。

编辑 [routes.example.yaml](../ros/meic_livo/config/routes.example.yaml) 的本地副本。实际影响路线的两个字段是 `policy` 和 `itinerary`。

| policy | 地面上 L1 | L1 下地面，仅训练 | 入口不可用时 |
|---|---|---|---|
| `ramp_first` | 优先坡道 | 优先坡道 | 起步前允许试阶梯 |
| `stairs_first` | 优先阶梯 | 优先阶梯 | 起步前允许试坡道 |
| `ramp_up_stairs_down` | 坡道 | 阶梯 | 停车，不换路 |
| `stairs_up_ramp_down` | 阶梯 | 坡道 | 停车，不换路 |

默认 `profile: match` 和 `itinerary: [entry_up]` 只上到传递区平台。需要继续前往 L2 时可写 `[entry_up, upper_up]`。从 L1 单独上高台用 `[upper_up]`，从 L2 回 L1 用 `[upper_down]`。下行车头朝行进方向，使用独立动作标志和正向速度，不是倒着重放上行。

完整往返训练可把以下三行替换到模板中，保留其余字段。

```yaml
profile: training
policy: ramp_up_stairs_down
itinerary: [entry_up, upper_up, upper_down, entry_down]
```

[国内女娲补天 V4](https://www.robocon.org.cn/sys-nd/142.html) §4.3.2 规定 BR 进入 L1 后除重试外不能回到地面区。比赛配置会拒绝包含 `entry_down` 的任务，不会把重试当成自动下行许可。跨层顺序必须连续。L1 和 L2 之间是 300 mm 直坎，使用单独的 `upper` 动作。两种入口策略不改变这段动作。

用 `enabled` 明确禁用不使用的通道。固定路线缺少必需通道会在加载时拒绝。优先模式仅在下位机无相应能力、Nav2 明确拒绝或中止、以及到达入口后持续观测到阻挡或局部支撑缺失时尝试备选。已接近入口时先停车，确认仍在本层平地且稳定至少 0.55 s。没有持续点云、TF 失效、取消导航、失去许可或进入 ALIGN 后出错，一律锁停。单段内不会反复来回切换。

## 2. 实测和启动条件

1. 在同一个 `map` 下测量 [坡道](RAMP.md) 和 [阶梯](../ros/meic_livo/config/stairs.example.yaml)。`first_edge` 为从低处看第一道立面底边的中心 `[x,y,z,上行偏航弧度]`。长度一律用米。上、下方向从同一份测量生成。L2 的接近点选取实际允许、避开塔和边缘的直线通道。起点、落地区都要有足够的完整平地。
2. `surfaces` 每行是距第一道立面的水平距离与相对起点地面高度。按 V4 第 14 页和附录 3，入口有三块 300 × 1000 mm 踏面，示例相对高度为 150、300、450 mm。按 L1 的 600 mm 标高，示例在 900 mm 处再进入传递区。**最后一次 150 mm 高度变化是基于标高的建模，在实场复测**。实物与剖面不符时不要启用。车体参考点绝对高度需扣除平地 `base_z`。
3. 外廓包含全部伸出机构、传感器和携带物，按车体中心对称包络填写最大长宽高。两个仿真模板使用不同传感器假设，实车组合路线必须统一为同一台车的实测最大外廓、TF、点云话题和 `base_z`。同时测量定位误差上界、最差反应时延及制动减速度。超出模板支持范围要重做几何和制动验证。
4. 提供带采集时间的注册单帧地面点云和 6D `map → base_link` TF。移除自身回波，不能使用累积地图代替最新扫描。检查每个踏面、两侧和落地区能否在同一观察位看到。[MID360 规格](https://www.livoxtech.com/cn/mid-360/specs)给出的正装竖直视场为 −7° 至 52°。正装近处可能看不全台阶。应按真实安装验证视场、遮挡、外参和里程计，不能用虚构的支撑点补齐。
5. 平地接近需要已运行的 Nav2。将实际底盘输出的唯一速度话题重映射到 `/meic/route_cmd_vel`，或者修改 `nav_twist_topic` 为已有的独占话题。禁用直连电机输出。Nav2 全局和局部代价地图都应阻止进入坡面、台阶、平台落差、围栏和比赛禁区。确认每层的定位和代价地图可用，不能让平面规划器自己抄近路跨坎。使用全向 XY 平移、独立原地转向的控制配置。留足制动距离，靠近入口减速。推荐将到点误差控制在 20 mm 和 0.05 rad 以内。
6. 按 [串口协议](SERIAL.md) 联调，先独立验证急停、断链、失电保持、驻坡、上下阶执行、负载和防坠保护。上下阶对应不同的能力位。无论速度请求如何，下位机都必须能自主限速、制动和安全保持机构。上位机无法保证机构受力、轮胎附着或断电安全。

实测确认后才在本地填写 `surveyed`、`brake_verified`、`mechanism_verified`、下行的 `descent_verified` 和路线的 `nav2_keepouts_verified`。默认要求空载。只有经过验证的 L1↔L2 任务允许设置 `loaded_upper_verified: true`，执行中持矿状态改变仍锁停。低电平启动，待收到空闲、制动正常且 READY 从 0 到 1 后自动执行。

```bash
# 只在测试环境满足上述条件后使用，不可与其它 UART 桥同时运行
ros2 launch meic_livo traverse.launch.py route:="$PWD/local/routes.example.yaml" \
  params:="$PWD/local/meic.yaml" execute:=true
```

## 3. 单独调试阶梯

以下命令任选一个，默认只读。单段模式从指定平地起步，不调用 Nav2。无下位机回包时只读预览不会生成虚假的动作完成。可配合已录制的 `/meic/robot_state`、点云和 TF，使用 `use_sim_time:=true` 与 `ros2 bag play <目录> --clock`。实串口禁止仿真时钟。

```bash
ros2 launch meic_livo stairs.launch.py section:=entry route:="$PWD/local/stairs.example.yaml"
ros2 launch meic_livo stairs.launch.py section:=upper route:="$PWD/local/stairs.example.yaml"
ros2 launch meic_livo stairs.launch.py section:=upper direction:=down route:="$PWD/local/stairs.example.yaml"
ros2 launch meic_livo stairs.launch.py section:=entry direction:=down profile:=training route:="$PWD/local/stairs.example.yaml"
```

| 状态 | 预期行为 |
|---|---|
| WAIT | 上行车心在第一道立面前 1 m，下行在上沿前 0.51 m。初始横偏不超过 70 mm、偏航不超过 0.11 rad，并满足动态边距 |
| ALIGN / APPROACH | 各踏面和平台 5 条横向采样带重复确认后在平地转正、平移到中线。距边约 0.45 m 时停车，横偏 ≤14 mm、偏航 ≤0.021 rad 才请求 |
| REQUEST | 零速发同一任务号，0.8 s 内等对应 RUNNING，先前任务或提前成功回包不能开闸 |
| CROSS | 入口默认上 0.11、下 0.08 m/s，直坎上 0.075、下 0.06 m/s。下位机控制抬升落轮，上位机只给速度和动作许可。偏离中线超过 45 mm 或预计侧边距小于 100 mm 锁停 |
| SETTLE / HOLD | 车心目标为越过末沿 0.50 m。检查落地高度误差 ≤40 mm、车尾脱离边缘、姿态恢复及停稳。连续任务还要等空闲回执和停车复核 |
| DONE / FAULT | 保持停车。检查原因后在安全平地重新开始，禁止中途强行接管 |

状态话题 `/meic/route/status` 中的 `phase` 是任务状态，`segment` 是路段状态，`history` 记录换路原因。看 `lateral_m`、`predicted_edge_m`、`floor_z_m`、`missing_cells` 和 `reason`。单段检查 TF 最多 120 ms、点云最多 160 ms、回执最多 150 ms。近场遮挡后部分支撑依靠接近时的观测，细小缺口、盲区内新障碍和共同漂移仍有漏检可能。

## 4. 复现仿真

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r sim/requirements.txt
.venv/bin/python sim/ramp_mujoco.py --jobs 4 --trials 40 --output log/ramp
.venv/bin/python sim/stairs_sim.py --output log/stairs
.venv/bin/python sim/mission_sim.py --csv log/mission.csv
```

| 覆盖 | 本次结果 | 验证边界 |
|---|---|---|
| [坡道](../sim/ramp_results.csv) | 55/55 符合预期 | MuJoCo 轮地接触、摩擦、重力、转向、制动和故障。详见 [RAMP.md](RAMP.md) |
| [阶梯与直坎](../sim/stairs_results.csv) | 27/27。8 次正常通行各启动一次机构，19 次异常按预期拒绝或锁停 | MuJoCo 场景射线交叉核验、20 Hz 扫描、9% 随机丢点、60 ms 指令延迟、抬升停顿。用运动学模拟下位机和高度变化，没有建模机构接触力、实车遮挡或翻覆 |
| [连续路线](../sim/mission_results.csv) | 12/12。四种完整往返、两种入口受阻和拒绝、固定策略受阻、缺少爬升能力、坡中断流 | 调用真实选路、控制和协议代码，平地 Nav2 结果与地面采样为合成输入，没有运行真实 Nav2 规划器 |

阶梯正常组使用离地 0.82 m、车心后 0.16 m、主要向下覆盖的模拟扫描器。40 cm 高正装盲区场景拒绝起步。各组传感器和底盘参数仅用于软件回归，不能把仿真的边距、速度或成功率直接当成实车性能。
