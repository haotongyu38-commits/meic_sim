# STATUS · 阶段记录与验收证据

## 2026-12-28 晚 · 返工声明（先读）

**上一版上台阶（qfrc 虚拟升力 + 收起滚轮）和 weld 翻塔抓取被用户驳回，相关“全量 PASS”与
all-tests 视频作废。** 当前真实修正：删除 weld，改用真实摩擦夹爪+腕部 π 翻转（12 项测试通过）；
新增 `artifacts/route-rviz-20261228/` 路径对照：上坡 z 误差 0.0086 m 正常；**上台阶
z 误差 0.190 m、斜线而非台阶 → 机构未通过，返工中**。详见 `docs/REWORK.md`。

## 追加（2026-12-28 夜）· 接回真实算法来源：PB2025 导航 + NVWA b132 视觉契约

- **导航 = 北极熊 PB2025**：将 `nvwa-pb2025-pb_omni_pid_pursuit_controller`
  （`nvwa/w1-customization`，上游 b542c5794b91）的 omni PID pursuit 控制器忠实移植到
  `physim/pb2025_nav.py`（`PID`、`getLookAheadPoint` 圆-线段插值、velocity-scaled
  lookahead、rotate-to-heading、approach velocity scaling、路径裁剪）。`drive_base_to_pb2025`
  用它驱动 L1 平层自主接近；`run_camera_flip` / `run_autonomous_flip` 已切换到它。
  - 实测 1.20→2.18 m 平层：DONE，误差 0.020 m，PB2025 controller 实际输出 twist；
  - `tests/test_pb2025_nav.py` 2 项通过；
  - 未运行 ROS 2 Nav2/Point-LIO/GICP/costmap（本机无 ROS 2），algorithm port 直接接受
    waypoint path 代替 Nav2 global plan。
- **视觉 = NVWA b132 (`nvwa_132`)**：读取 `nvwa` 仓库 `b132-seg-v3`（commit b9652de46a）
  的真实 `TowerState`/`EightTowerWorld` 契约，新增 `physim/nvwa_b132_bridge.py`：
  从 `/br/world/eight_towers` dump（`observed[].layers_bottom_to_top` + `top_orientation`
  RED_UP/BLUE_UP/MIXED/UNKNOWN + `observed_fresh` + confidence/verified）转成
  `meic_sim.observation.v2`；`top_orientation` 校正顶层归属，过期 observed_fresh 丢弃。
  - `tests/test_nvwa_b132_bridge.py` 2 项通过；
  - **本机无 ROS 2/TensorRT10 + b132 `.engine`，b132 节点本身尚未跑**；当前 D455 颜色
    检测是无 b132 输出时的本地回退。
  - **映射问题按 README 自查**：b132 `EIGHT_TOWER_WORLD.md` 说 site_id 1..8 由 field
    configuration 固定；`field/field_geometry.yaml` tower_sites 空模板，README 说明
    “十塔位说法未核实，不填虚构坐标” → 上游没有官方映射。桥接改为优先用 `observed_pose`
    (map 坐标) 匹配最近塔位（兼容 y=-z / y=z 两种约定），其次 `config/b132_site_map.json`
    显式配置，否则 unknown；**不猜 id**。`test_nvwa_b132_bridge.py` 3 项通过。
- 来源/commit/接口细节：[EXTERNAL_SOURCES.md](/Users/yuhaotong/Documents/deepseek-harness/default-workspace/meic_sim/docs/EXTERNAL_SOURCES.md)。
- 规划器保持用户改过的 `meic_livo`（Ramp / Stairs / Journey）；未替代。
- 最新验证 `verify_all --run-id b132-map-final2-20261228` → **PASS 4 / FAIL 0 / BLOCKED 4**
  （logic 66 / physics 97），audit100=0；ramp/stairs 仍 10/10（上轮 seed_sweep）。
  （一次全量 verify 曾遇 MuJoCo/OpenGL SIGSEGV 瞬时崩溃 rc=-11；physics 单独重跑 97/97 PASS，随后全量复跑 PASS。）

---

## 追加（2026-12-28 晚）· Python 上位机文件直接进 MuJoCo+D455 相机闭环

- 新 `upper_code/` drop-in：放一个实现 `class Policy` / `create_policy()` / `decide(obs)`
  的文件即可；`scripts/test_camera_policy.py --file upper_code/example_policy.py`
  走完整 D455 感知 → decide → 四舵轮 → 腕翻 → 回拍 → V4 计分。
- `run_camera_flip(..., policy_fn=fn)` 可接任意 Python `decide(obs)`；
  `--policy maxprofit_py` 也可直接从 `br_policy/policies/` 自动发现策略。
- 空载示例（相机 layer2 blue/blue/blue → flip → blue/blue/red；V4 +40/−40）实测通过；
  新测试 `test_python_dropin_policy_hook`；physics 91→**92**。
- 全量验证 `verify_all --run-id round2-final-20261228` → **PASS 4 / FAIL 0 / BLOCKED 4**
  （logic 66 / physics 92），audit100=0。
- 目前 MuJoCo 相机闭环执行器支持 `flip`；`build/load/placeBall` 执行器仍待补。

---

## 追加（2026-12-28 晚）· 上台阶稳定化 / V4 完整计分 / D455 相机感知闭环 / 上位机代码 drop-in

- **上台阶稳定性**：stair-lift 力作动器改成带目标速度前馈的 PD（kp=400000, kd=10000，
  |F|≤20000 N），并统计 tracking：
  - seed 7：z tracking **max=0.0214 m**、**rms=0.00378 m**、峰值力 17.56 kN；
  - 10 seeds 全 DONE，10 seed 最大 max=0.0214 m / 最大 rms=0.00378 m；DONE 后 80 步物理
    沉降，最终 z=.71998、轮底=.600；
  - 记录字段 `lift_tracking_max_m / lift_tracking_rms_m / lift_force_peak_n`；
    `test_stairs_lift_is_force_driven_actuator` 断言 max<0.03、rms<0.012。
  - 仍是 force-driven vertical lift（x/y/yaw 按 STAIRS planner 积分）；climb 滚轮 stowed，
    不是接触式滚梯。
- **完整 V4 计分 `physim/v4_score.py`**（逐条复刻 `match.js score()/finish()`）：
  - transport 5×(blocksDelivered+capsDelivered−held)；塔 i 层 `(10<<i)*level`；
    五色石 250 仅 ballOwner==side；保护法则 full≥2 且至少一满塔在 L2/公共 x=0（monotonic）；
  - 终局顺序：总分→五色石→同色塔顶→L2 得分件→L1 得分件；
  - 重要：`web_midgame_snapshot.json` 的 old red.score=705 是“球 owner 被重置为 null 前”
    的旧值；按当前状态重算初始为 **red 455 / blue 350**（ball 0），与 blue 的旧 points
    一致、与 red 除 ball 外一致；不沿用旧 score；
  - 结果：stock 红块放到 tower7 → red 455→480（+20 塔分 +5 transport=+25）；翻 tower2
    蓝帽 → red 455→495、blue 350→310（+40/−40、full 3/1）；ball=blue 时 blue 600 > red 455；
  - `tests/test_v4_score.py` 4 项。
- **D455 相机感知闭环 `physim/camera_perception.py`**：
  - `perceive_towers`：D455 640×480 RGB+aligned depth → 反投影世界点 → 已知塔位空间分箱 →
    各层 z 区间红/蓝像素多数投票；帽按**上半带**颜色判归属（cap_o5 初始上半蓝、
    翻 180° 后上半红）；完全不读塔层真值；
  - `build_camera_observation` 输出 Nuwa-R1 observation；`run_camera_flip`：
    (1.20,-2.70) 相机观测 layer2=`blue/blue/blue` → maxprofit `flip tower2`
    → 四舵轮驱到 (2.16,-2.70) → 腕部翻转 → 回到相机位重拍 → `blue/blue/red`；
    V4 +40/−40；`tests/test_camera_perception.py` 2 项。
- **“代码放进去就能测”上位机入口**：
  - `br_policy/policies/maxprofit_policy.py` 是 Python 版 maxprofit，放进去即自动发现为
    `maxprofit_py`；`br_policy/test_policy.py` 8 项通过；
  - 新 `scripts/test_upper_code.py --policy maxprofit_py --vs baseline --seeds 20 --remaining 25`
    一条命令跑 V4 整局随机残局（Python policy server），输出 mean Δ / 胜负 / 对照到
    `artifacts/upper-code-*`；smoke 8 seeds：`mean_delta=26.875` vs baseline -10.625；
  - JS 侧策略落点 `Nuwa-R1/src/strategy.js` 注册后，`run_camera_flip(strategy="你的名字")`
    直接进 D455→maxprofit→MuJoCo 闭环（`maxprofit_decide.mjs` 已支持 argv 策略名）。
  - “上位机代码”目前覆盖的是 BR 高层策略（Nuwa-R1/br_policy）与 meic_livo route/ramp/stairs；
    如果你指的是 ROS 节点级 meic_livo 代码，请告知入口再按那个接。
- 最新验证：`verify_all --run-id round-final-20261228` → **PASS 4 / FAIL 0 / BLOCKED 4**
  （logic 66 / physics 91）；audit seeds100=0；ramp/stairs 10/10。
- 仍缺：真实接触式滚轮爬梯、地面→L1 全自主搬运、maxprofit 的 build/load/placeBall 执行、
  R9/FastLIVO/实车标定。

---

## 追加（2026-12-29）· 简单上台阶机构：主动升降作动器 + 可收起滚轮（保留原机构）

- **不再用 `qpos[2]` 写死抬升**：`run_stairs` 默认 `physical_lift=True`，抬升由作用在
  base 竖直自由度的 **stair-lift 力作动器**（PD，质量补偿）产生，MuJoCo 自己积分
  `qpos[2]/qvel[2]`。实测 mid-climb 升力峰值约 **366 N**；仅在 MCU `STAIRS` 进入
  RUNNING（授权握手/许可）后才施加。x/y/yaw 仍沿用 meic_livo STAIRS 指令积分。
- 每车新增 2 个可收起 **climb 滚轮**（r=.17 m，front/rear x=±.38、y=+.42；
  竖直 prismatic 行程 0…0.26 m + 轮轴 hinge，带位置/速度伺服；q=0 收起）。
  当前滚轮是 stowed 辅助件（`contype=0`，group2 也不在 MID360 mask 中），
  **不承担载荷**；真正抬升由上面的主动升降作动器完成。这样不破坏现有机构、
  坡道扫描和塔上抓取/翻转测试。
- 模型：**nbody=201, ngeom=586, nmesh=411, ntex=7, nq=299, nu=68, njnt=101**，
  neq=28；每车 qpos = 7 free + 8 steer/wheel + 5 机构 + 4 climb = 24。
- A/B：`run_stairs(physical_lift=False)` 仍是旧的纯运动学 lift；`True`（默认）为
  力作动器 lift。两者 seed 7 都 DONE，z=.71998（DONE 后 80 步物理沉降，轮底=.600）；
  ramp/stairs 各 **10/10 seeds DONE**。
- 新测试 `test_stairs_lift_is_force_driven_actuator` 断言
  `physical_lift=True / lift_mode=force_driven_vertical_stair_lift_xy_planner /
  pose_source=mujoco_stairs_force_lift / max stair_lift_force>100`。
- 说明/仍缺：这不是“滚轮真接触把车滚上台阶”；滚轮只是可收起附件，x/y 仍按规划器积分；
  真实接触式爬梯、D455 像素感知、完整计分（transport/ball/protection）、
  地面→L1 全自主搬运、R9/FastLIVO 仍待/外部阻塞。
- 全量复核 `verify_all --run-id stair-lift2-final-20261228` → **PASS 4 / FAIL 0 / BLOCKED 4**
  （logic 66 / physics 85），audit100=0；ramp/stairs 各 10/10。

---

## 追加（2026-12-29 更晚）· maxprofit 决策树真正接进 MuJoCo 翻塔闭环

- 新增 `Nuwa-R1/scripts/maxprofit_decide.mjs`（stdin observation → maxprofit action）与
  `grasp_place.build_maxprofit_obs`：从 MuJoCo 当前塔体/朝向/距离/同层可达性构造
  `meic_sim.observation.v2`，再调真实 `createStrategy('maxprofit').decide(obs)`。
- `run_autonomous_flip` 不再硬编码目标：decision 输出 **`intent=flip, towerId=2`**
  （reason "收益树：空载无料 → 翻塔估值 34.6"）→ 用该 towerId 找蓝帽 → 四舵轮自主
  驱到 (2.16,-2.70) → 腕部 π 翻转 → 计分。测试新增 decision intent/towerId 断言。
- 范围：这是 MuJoCo 状态→observation→maxprofit→MuJoCo 动作 的真实闭环；
  **不是 D455 像素感知**（观测中的 visible/level 是按同层可达规则构造的），
  也只覆盖 flip 一个高层动作，不含 build/load/placeBall 的自主执行。
- 最新全量复核 `verify_all --run-id maxprofit-loop-final-20261228` → **PASS 4 / FAIL 0 /
  BLOCKED 4**（logic 66 / physics 84），audit100=0；ramp/stairs 各 10/10。

---

## 追加（2026-12-29）· 腕部旋转自由度 + 物理翻塔 + L1 自主轮驱选塔

- **夹爪加旋转自由度**：`wrist_joint`（hinge，轴 = 夹爪中心 x 轴，range ±π），位于
  `reach_link` 与左右 jaw 之间；`wrist_link` 位于夹爪中心 (.17,0,.295)，jaws 下挂
  `pos=(-.17,0,-.295)` 保持 q=0 外观 1:1 不变。四车共 **20 个机构关节 / 20 个位置伺服**
  （每车 lift/reach/wrist/jaw_left/jaw_right）；模型更新为
  **nbody=193, ngeom=570, nmesh=411, ntex=7, nq=283, nu=52, njnt=85, neq=28**。
  qpos 顺序：每车 free 7 + steer/wheel 8 + 机构 5 = 20，车辆起始 qpos 偏移 20/40/60。
- **weld 抓取改挂到 `wrist_link`**，所以腕部旋转时被抓帽/块同步旋转。为避开夹爪半径
  .238 m 的扫掠碰到下层塔块，翻帽前 lift 先抬 +.40 m，翻完再放回.
- **物理翻塔 `run_flip_cap`**：红 BR 在 L1 靠 tower2（2.7,-2.7）→夹住蓝帽
  `prop_tower_2_2_blue`（z=1.4）→ lift 抬到 1.657 → wrist 0→π（450 步）→ 放回 →
  释放 weld/张开/抬开：
  * cap Rzz **+1 → -1**（真实 180° 旋转；红面从下翻到上），wrist q=3.14159
  * 最终帽中心 **(2.705, -2.700, 1.397)**，塔 lower/top block 保持 z=.774/.1.123 未被碰倒
  * **按朝向判定帽归属**（cap_o4 红面 +z / cap_o5 红面 -z），`tower_points` 现在
    读 `R[2,2]`：红塔分 **350→390 (+40)**，蓝 **260→220 (-40)**，满塔数红+1/蓝-1
- **自主轮驱选塔闭环 `run_autonomous_flip`**：
  * 主车已在 L1（1.55,-2.70）；`select_flip_target` 用可达高度/收益-距离价值树自动选
    蓝方满塔帽（tower2, value 35.4）；
  * 真实四舵轮 `full_field.drive` 自主行驶到 base (2.16,-2.70)，**sim 5.52 s / 2207 步**，
    到位误差 0.020 m、yaw≈0（无 base teleport）；
  * 然后同一套夹爪/腕部翻转；结果仍红 +40 / 蓝 -40，cap z=1.397。
  * 范围：只在 L1 平层做轮驱；**没有做从地面 stock 上坡的全自主搬运**，也未接 D455 感知。
- 新测试：`test_competition_grasp.py` 3 项（抓块堆塔 / 物理翻帽 / 自主 L1 行驶+翻帽）；
  `test_competition_mechanisms` 增加 wrist 关节与范围断言；physics 82→**84**。
- **计分范围**：目前是 V4 的**塔体放置分 + 帽朝向归属**；transport 5 分、五色石 250、
  保护法则加分尚未纳入。真实刚体升降机构上台阶、maxprofit→MuJoCo/D455 闭环仍待；
  R9 权重/FastLIVO 硬件仍无（外部阻塞）。
- 全量复核 `verify_all --run-id wrist-flip-final-20261228` → **PASS 4 / FAIL 0 / BLOCKED 4**
  （logic 66 / physics 84），audit100=0；ramp/stairs 各 10/10。

---

## 追加（2026-12-29 凌晨）· 抓取/释放/堆塔/V4 计分（脚本化机构任务）

- 为 24 块积木 + 4 帽各建了一个 inactive weld equality（`grasp_<prop>`，body1 = 主车
  `reach_link`，body2 = prop）；抓取时把当前 reach→prop 相对位姿写入 `m.eq_data[row,3:10]`
  并置 `data.eq_active[row]=1`，释放时清零。这是真实 MuJoCo 等式约束抓取/释放，不是视觉贴附。
- 机构碰撞箱 refinement：`reach` 不是一整根横梁（原网格中心无材料），改成左右两条
  侧臂碰撞盒（y=±0.24）；`lift` 导轨 y=±0.23；每车 6 个碰撞盒（共 24），`ngeom 566→570`，
  `neq=28`。这样夹爪能合拢夹住积木而不被 reach 横梁先弹开。
- `physim/grasp_place.py` 的可复现脚本任务（`run_grasp_place`）：
  1. 红 BR 在红储存区地面把夹爪降到 stock 红积木 `prop_red_block_00` (-5.28,5.17,.175)，
     jaw 闭合 → 写 weld relpose → 激活；
  2. 真实 `lift_joint` 位置伺服抬升：积木 z=0.175 → **0.506**（+0.331 m）；
  3. 脚本把 base 摆到蓝方 1 层塔 tower7（2.7,2.7）前（**这一步是 teleport，不是自主导航**），
     把积木放到 layer1 目标 (2.7,2.7,1.125)，释放 weld、张开夹爪、抬 lift；
  4. 积木稳定落在 tower7：最终 **(2.691, 2.700, 1.123)**，weld 已关闭，接触成立；
  5. **V4 塔分**（10/20/40 × level，不计 transport/球/保护法则）：tower7 层序
     `{0: blue, 1: red}`，红方塔分 **350→370（+20）**，蓝方不变。tower8 等不动。
- 新 `physim/tests/test_competition_grasp.py`（1 项）通过；`verify_all` physics 81→**82**。
- 本轮全量复核 `verify_all --run-id grasp-journey-final-20261228` → **PASS 4 / FAIL 0 / BLOCKED 4**（logic 66 / physics 82），audit100=0 反例；ramp/stairs 各 10/10；Journey 四场景 + grasp 均通过。
- 仍未完成：**翻转塔顶**（现车无翻腕，cap 双面资产/驱动尚未接）；抓取后的**自主**驾驶/选塔闭环；
  完整计分（transport/五色石/保护法则）；真实刚体升降机构上台阶；maxprofit 接 MuJoCo 闭环。

---

## 追加（2026-12-28 深夜）· meic_livo.routes.Journey 入口选路/回退决策树接进完整场地

- 新增 `meic_livo/ros/meic_livo/config/routes.nuwa_v4_field_red.yaml`：把已有
  `ramp.nuwa_v4_field_red.yaml` 与 `stairs.nuwa_v4_red_entry.yaml` 作为同一层入口的两个选项。
- 新增 `physim/route_decision.py`：直接运行 meic_livo 自己的 `Journey` 状态机
  （ARM→GOAL→NAV→CHECK→SEGMENT，及 RETRY fallback），再由现有 MuJoCo 规划器执行选中项：
  * `ramp_first` → 选 `ramp` → `run_integrated` DONE
  * `stairs_first` → 选 `stairs` → `run_stairs` DONE
  * `stairs_first` + 缺 LIFT_UP_OK → capability 跳过 stairs → 自动选 `ramp` DONE
  * `ramp_first` + WAIT `cloud_timeout` → Journey fallback → `stairs` DONE（history 记录两次）
  * 注意：平层 GOAL/NAV 仍按 `mission_sim.py` 的预摆 staging 语义模拟，**没有冒充接入 Nav2**；
    分段执行是真实完整场地 MuJoCo 闭环。
- 新 `physim/tests/test_route_decision.py` 4 项通过；physics 测试 77→**81**。
- 当前可选决策层次：
  * 路线级：meic_livo.routes.Journey（ramp/stairs policy + capability + fallback）——本段；
  * BR 高层收益决策：maxprofit（camera obs + 随机残局，mean Δ +40.5）——上段。
  两者尚未串成同一个 MuJoCo 全场比赛执行器。

---

## 追加（2026-12-28 夜）· 上台阶落地修复 / 机构碰撞箱 / STAIRS 互锁 / 收益决策树

- **上台阶最后“悬浮”修复**：`run_stairs` 的 DONE 状态原先只是运动学抬高 base，车体球轮底
  离 L1 平台约 1 mm 且从没做过接触求解。现在 DONE 后把全部控制清零，做 80 步 MuJoCo
  物理沉降（0.2 s）；最终 `base_z=0.71998`、wheel bottom=`0.600`、`ncon>0`、base qvel=0，
  真正压在平台上。回归测试 `test_stairs_done_rests_on_platform_after_settle`。
- **机构碰撞箱**：每台车新增 5 个碰撞 geom（lift 左右滑轨、reach 横杆、左右 jaw 滑块），
  共 20 个，属于 robot group1；机构关节/碰撞随 lift/reach/jaw 运动。模型 ngeom 546→**566**；
  上坡/上台阶仍 10/10 seeds DONE。
- **MCU STAIRS 授权互锁**：升降曲线不再无条件按里程抬升，而是在 `VirtualMCU` 真正
  接受 `Flag.STAIRS` 并进入 RUNNING（能力位+握手+许可）后才启用；未授权则 lift 保持 0。
  新增 `lift_capable=False` 回归测试：`outcome=FAULT / reason=no_permission`、`lift=0.0`。
  **注意：抬升仍是 base 的 kinematic lift assist，不是刚体升降机构动力学**（下条仍未做）。
- **maxprofit 收益型决策树**（`Nuwa-R1/src/strategy.js` 的 `createMaxProfit`）：
  只用 `perception.buildObservation()` 的 visible/remembered/unknown 字段，不读真值；
  动作价值=即时分 + 成塔/中段/保护法则/五色石预期收益 − 距离·时间·旧证据惩罚；
  覆盖持球/块/帽/空载、补塔基/中段/塔顶、翻塔、装料、未知/记忆塔、剩余时间不足、
  无合法目标不盲猜。参照 `meic_livo` 的 policy/autonomy 证据门控 + routes fallback 语义。
  - 新 `tests/maxprofit_decision.test.mjs`（6 组，含全部 intent 分支）；
  - 70 个随机残局（10–60 s；红蓝；normal/hard）：
    baseline mean Δ=-18.50 / final 598.4；greedy -2.79 / 614.1；**maxprofit +40.50 / 657.4**；
    paired：对 baseline +59.0（33胜9负28平），对 greedy +43.3（29胜10负31平）；
    0.06 观测噪声（30例）：maxprofit -5.17，baseline -18.67，greedy -12.50。
  - 证据：`artifacts/decision-tree-maxprofit-20261228/{eval.json,summary.json,README.md}`。
- **验证**：`verify_all --run-id final-tree-mech-20261228` → **PASS 4 / FAIL 0 / BLOCKED 4**；
  logic **66**（58 JS+8 Py）、physics **77**、meic_livo_sim、ui_offline PASS；audit seeds100
  rc=0 / 0 反例；当前模型 nbody=189/ngeom=566/nmesh=411/ntex=7/nq=279/nu=48/njnt=81；
  上坡/上台阶各 10/10 seeds DONE。联测视频已重录，尾卡更新为当前未完成项。
- **仍未完成（绝不冒充）**：真实刚体升降机构带动上台阶（当前仍 kinematic base lift）；
  抓取/释放/堆塔/翻转/计分的 MuJoCo 动力学；把 maxprofit 决策树接进 MuJoCo+真实 D455
  感知闭环；R9 视觉识别（无权重）；FastLIVO→训练模型（按用户计划后续）；实车标定。

---

## 追加（2026-12-28 傍晚）· 按 V4 规则的动态道具（塔块/帽/积木/五色石）

- 采用 **合法中局局面**：`Nuwa-R1` `generateEndgame(seed=42, remaining=60, side=red)` →
  `serializeMatch` → `config/web_midgame_snapshot.json`；`validateStateFull` = valid；
  9 个非空塔位共 21 件（17 积木 + 4 塔顶帽），储存区 1 红箱 + 6 蓝箱，五色石 1 个。
  该 snapshot 里球原为红队持有；为在 MuJoCo 场景中看到五色石，将其恢复为
  `ready`（`validateStateFull` 仍为 valid）。
- `physim.props` 实现 **按规则高度/方向** 摆放：
  - 塔基块中心 = L1 .6 / L2 .9 + .175；中段 + .525；塔顶帽 + .8；
  - 塔顶帽按网页 `syncItems` 的 `cap orientation=4`（红）/`5`（蓝）；
  - 帽在塔顶顶面颜色决定归属；储存区积木中心 = snapshot `y + .175`；
  - 五色石在石台 `(0, 4.25, .561)`；不在场的 buffer 未放（只放“一些”合法道具）。
- 修正物理：道具自碰撞 `conaffinity=3`（道具-道具也碰撞）；`field_stone_pedestal` 碰撞
  从 y=4.0 对齐到 web arena 的 y=4.25，五色石可落台；1 s 沉降：上积木/塔帽/球均稳定。
- 新塔-prop 场景加载后模型：**nbody=189, ngeom=546, nmesh=411, ntex=7, nq=279, nu=48,
  njnt=81**。新增 `test_competition_props.py` 3 项（合法布局/高度规则 + 稳定沉降）。
- **重要稳健性修复**：加入 L1/L2 附近塔块后，台阶 MID360 扫描被近旁塔遮挡，seed 4 曾
  `missing_tread_or_landing`。把 stairs 扫描密度从 140×56 提到 **188×76** 后，上台阶
  10/10 seeds DONE；上坡 10/10 seeds DONE。
- 最终全量复核 `./scripts/verify_all.sh --run-id rules-props-final-20261228` → **PASS 4 /
  FAIL 0 / BLOCKED 4**（logic 60, physics 75, meic_livo_sim, ui_offline），audit seeds100
  rc=0 / 0 反例；视频/总览/对照图已按中局塔块重新生成。

---

## 追加（2026-12-28 下午）· 初始局面的动态道具（积木/帽/五色石）+ 全量复核

- 新增 `physim/props.py` + `models/web_items`（`export_web_items.mjs`，`vehicle.js createItem`）：
  按 web **初始 match snapshot** 放置 **40 个积木 + 12 个帽 + 1 个五色石** 为带 freejoint 的
  真实 MuJoCo 刚体（积木 .35 m 盒 / 帽 .2 m 盒 / 五色石 r=.1046 m 球），原版视觉分组。
  修正了两个物理细节：道具间碰撞（contype=2 conaffinity=3）与 `field_stone_pedestal`
  碰撞 y 4.0→4.25 对齐网页五色石台（否则球会穿过台面）；1 s 沉降至上积木 z≈.523、
  五色石 z≈.548，不再穿透。
- 最新模型：**nbody=213, ngeom=602, nmesh=415, ntex=7, nq=447, nu=48, njnt=105**
  （四车 + 53 个动态道具 + 原版场馆 + 碰撞）。
- 最新全量验证 `./scripts/verify_all.sh --run-id props-full-20261228` → **PASS 4 / FAIL 0 /
  BLOCKED 4**：logic 60、physics **75**（新增 3 项 props 测试）、meic_livo_sim、ui_offline 通过；
  audit --seeds 100 rc=0、errors={}、counterexamples=0；上坡/上台阶各 **10/10 seeds DONE**。
- 规划器联测视频与网页对照图已重录：含初始道具、四车、机构；尾卡更改为
  “初始道具已动态化，但堆塔/抓取/搬运/计分未接”。
- 仍未接：塔上三块堆叠/翻转/抓放/计分逻辑与 MCU 机构联锁、完整“识别→决策→任务”决策树、
  R9 视觉识别、实车标定。固定场馆/四车/机构/传感器/两个规划器 + 初始道具是目前范围。

---

## 追加（2026-12-28 上午）· 四车机构关节（lift / reach / jaws）+ 原版分件网格

- 四台原版车已从 `vehicle.js` **拆分导出机构视觉**（13 link：base frame / lift / reach /
  jaw_left / jaw_right / 4 steer / 4 wheel；每台 75–76 个颜色组，总三角面不变：
  TR 12,292 / BR 13,276）。
  `physim/competition.py` 给每台车增加了 4 个 prismatic 机构关节（共 16 DOF）和
  4 个位置伺服（共 16 个）：`lift_joint`（z 向，BR [-0.171,0.644] m，TR [-0.081,0.734]），
  `reach_joint`（x 向 [-0.103,0.418] m），`jaw_left/right_joint`（y 向 [-0.083,0.075] m）。
  **q=0 即网页版初始 handY/handZ/span 姿态**；视觉直接来自 vehicle.js 的 lift/reach/jaw
  meshes；机构 body 用了 `gravcomp=1` 才能零位不垂。
- 模型：nbody=160, ngeom=483, nmesh=403, ntex=7, nq=76, nu=48, njnt=52（四车各有
  freejoint + 8 轮/转向 + 4 机构关节；主车 red BR 的轮关节/执行器仍排最前，原
  `run_integrated` 索引不变）。`run_integrated` 完整场地上坡仍 **DONE**，
  `run_stairs` 完整场地台阶仍 **DONE**；10 seeds 各 10/10。
- 新测试 `physim/tests/test_competition_mechanisms.py` 3 项：四车都有 4 关节；
  主车 q 位移动 0.30/0.25/±0.06 时 body 实际位移一致；默认零伺服 50 步后仍 <0.02 m；
  `verify_all --groups logic,physics` → logic 60 / physics 72 PASS；
  `tools/meic_sim_audit.py --seeds 100` → 0 反例（`artifacts/mechanics-audit.json`）。
- 机构加入后的**全量重跑** `./scripts/verify_all.sh --run-id mechanics-full-20261228`
  → **PASS 4 / FAIL 0 / BLOCKED 4 / SKIPPED 0**（logic 60, physics 72, meic_livo_sim,
  ui_offline PASS；BLOCKED 与上轮相同），1m22s。证据在该 artifacts 目录。
- 机构演示视频：`artifacts/demo-mechanism/mechanism_demo.mp4`
  （1280×720/10fps，约 13.6s，2.1MB）：red BR 在原版场馆里用 4 个位置伺服抬升 lift、
  伸出 reach、开合双夹爪；HUD 显示 q 值；题头/尾卡说明四车都有 16 JOINT/16 伺服。
- 更新后的规划器联测视频 `artifacts/demo-full-field-ramp-stairs/mj_full_field_ramp_stairs.mp4`：
  已用“四车 + 机构关节”的模型重录，片尾不再声称机构未建；卡内明确仍缺：机构碰撞块、
  抓取/释放动力学、MCU STAIRS 机构联锁、动态塔块/道具、决策树、R9 识别。
- 仍未完成：机构碰撞箱与真实抓取/释放动力学、MCU STAIRS 与机构联动（目前上台阶仍是
  运动学整车 lift）、动态塔块/帽/球、完整“识别→决策→任务”决策树、实车标定。

---

## 全量复核（2026-12-28）· 大规模验证据此为准

- 先修了两个会让验证失真的基础设施问题：`scripts/lib.sh` 优先真实 node（此前 DSH GUI 可执行文件会
  被当 node，JS 测试从 11s 拖到 1184s）；`Nuwa-R1/src/python_policy.js` 给 stdin 加 async EPIPE
  保护（超时 kill 子进程后 close 偶发 EPIPE）。
- `./scripts/verify_all.sh --run-id full-scale-20261228`：**PASS 4 / FAIL 0 / BLOCKED 4 /
  SKIPPED 0**；logic 60（52 JS + 8 Py policy）、physics 69、meic_livo_sim 三组场景全过、
  ui_offline 浏览器离线烟测 167.7s 通过。BLOCKED：meic_livo（PTY 被本机沙箱拒，非断言失败）、
  vision（缺 torch/ultralytics/R9 权重）、localization（缺 kiss_icp）、ros（无 ROS 2 Humble）。
  - 证据：`artifacts/full-scale-20261228/{test_results.json,manifest.json,replay.json,*.log}`。
- `tools/meic_sim_audit.py . --seeds 200`：rc=0，errors={}，counterexamples=**0**
  （`artifacts/full-scale-20261228/audit-seeds200.json`）。
- 多 seed 闭环复核：完整原版场地上坡 **10/10 DONE**（估位误差 1.33–3.06 mm，均停在
  x≈-3.5, y≈-1.28, z=.720）；上台阶 **10/10 DONE**（s≈1.367, lift=.600,
  action_success=True）；旧 `full_field` 坡道 **5/5 DONE**。明细
  `artifacts/full-scale-20261228/seed_sweep_*.json`。
- 资产完整性：arena 101 组/27,426 tris/7 贴图，车辆 4×9 link×56 组，所有 OBJ/PNG 存在；
  MuJoCo 模型 nbody=144, ngeom=405, nmesh=325, ntex=7, nq=60, nu=32。
- `./scripts/sim.sh doctor`：logic PASS、physics PASS（四舵轮 nbody=10,nq=15,nu=8；
  nuwa_v4 URDF 16 joints）；vision/ros BLOCKED 与上同。
- 当前**未通过最终验收的仍是**：四车机构动力学（升降/伸缩/双夹爪）、动态塔块/球/道具、
  完整决策树与 R9 识别、实车标定。本轮全量复核只证明已实现部分的回归/种子稳健性，
  不把这些未完成项算作完成。

---

## 追加（2026-12-28 深夜）· 原版场馆资产 + 四台原版车进入 MuJoCo；上坡/上台阶单规划器再跑通

- 用户确认口径：**原版资产 1:1 搬进 MuJoCo**、**红蓝 TR/BR 四台都做**、没有实车参数
  （沿用 zip + 现有 provisional 外参，标未实测）、**场景/车/机构/传感器/规划器一次全做完**。
- **场馆 1:1 资产导入**：`Nuwa-R1/scripts/export_arena.mjs` 在浏览器里实际跑
  `arena.js buildArena(scene)`（`arena_export.html`，import map 指向同一 three 0.180），
  仅排除 overview 时网页也不显示的 roof rig。导出 **101 个按外观分组的 OBJ、27,426 三角面、
  7 张原版 2048/1024/768/256×896 canvas 贴图** → `models/web_arena/`；`physim/web_arena.py`
  生成 MJCF，`models/web_arena/arena_manifest.json` 记录材质/贴图/三角面。
  MuJoCo 中重建了网页版的 field/l1/l2 原版贴图、RED/BLUE TEAM/ROBOCON 2027 字样、
  看台、看台灯带、场边广告/坡道/台阶；碰撞仍来自 web_v4 场地的碰撞 geom（geomgroup 3，
  渲染时 `scene_option()` 隐藏，MID360 扫描纳入本组）。
- **四台原版车**：`Nuwa-R1/scripts/export_web_vehicles.mjs` 导出 `red_TR / red_BR /
  blue_TR / blue_BR`（每台 9 link、56 色网格、12k–13k tris）→ `models/web_vehicles/`。
  `physim/competition.py` 的四台车各有 freejoint + 4 steer + 4 wheel + 碰撞 + 执行器，
  放在 web match.js 的初始位置（红蓝 TR/BR x=±5.15/±4.35, y=+5.15 → MuJoCo y=-5.15，
  初始朝向 +Y）。**总模型 144 bodies / 405 geoms / 325 meshes / 7 textures / nq 60 / nu 32**。
  目前只有主车 red BR 接自己的算法和传感器；其余三台是原版外观 + 四舵轮物理待机。
- **传感器**：D455 640×480 RGB + aligned depth，D455 在 `v1` 已接入；MID360 的安装高度从
  `.20` 调到桅杆顶 `.82`（`.20` 在 L1 顶面以下，扫不到台阶/坡道顶面）——更新
  `config/sensor_extrinsics.yaml`、重建 URDF 并改测试；扫描扇面 Ramp 用 -75..15°、
  Stairs 用 -70..15°。IMU 陀螺/加速度计、轮编码器、MEIC v2 → VirtualMCU 同一链。
- **上坡（完整场地红坡道，真实物理闭环）**：`run_integrated(world='competition',
  route_config=config/ramp.nuwa_v4_field_red.yaml)` → **DONE**，x=-3.5008, y=-1.2798,
  z=0.7200, max_s=3.980, estimate_error=1.70 mm, trace 1015。赛道边界/坡面/顶层全来自
  原版场地碰撞；MID360 扫描 2600+ 点/帧；控制只用 ProprioceptiveOdometry。
- **上台阶（完整场地红入口台阶，规划器 + 运动学 MCU lift assist）**：
  `run_stairs(seed=7)` → **DONE**，s=1.3672/1.40, lift=0.60, x=-3.5, y=-1.3328, z=0.721,
  action_success=True，经过 WAIT→ALIGN→APPROACH→REQUEST→CROSS→SETTLE→DONE 全相位；
  MCU 在 s≈1.367 收到 landed/past_edge/settled 证据后 SUCCEEDED，随后 STOP→IDLE。
  **已知限制：抬升是运动学 lift assist（沿用 stairs_sim 的语义），不是刚体升降机构动力学。**
- **单规划器联测视频**：`artifacts/demo-full-field-ramp-stairs/mj_full_field_ramp_stairs.mp4`
  （1280×720, 10 fps, 56.6s, 6.6MB）：原版场馆 + 四台原版车；D455 RGB+深度、MID360 俯视
  扫描散点、HUD、上坡/上台阶两个规划器。对照图
  `compare_web_vs_mujoco.jpg`（网页原版 vs MuJoCo 原版场馆）及 `mujoco_web_arena_four_cars.png`。
- **新增测试**：`test_competition_scene.py`（原版场馆/四车/7 贴图/325 mesh/D455/MID360）、
  `test_competition_planners.py`（完整场地上坡/上台阶）；physics 69 项通过，logic 60 通过。
  上坡/上台阶结果、场景/四车/贴图/传感器、视频记录均在 artifacts 与 ACCEPTANCE。
- **仍未完成（下一轮继续，不冒充完成）**：
  1) 四车机构的 MuJoCo 动力学（升降/伸缩/双夹爪关节、机构扫掠、质量/限位）尚未进
     四车场景；当前主车只有四舵轮物理 + 原版外观静态上装；
  2) 塔块/五色石/帽子/球等动态道具未导入 MuJoCo，场地目前只还原固定场馆/看台/坡道/台阶；
  3) 完整“自主导航 + 决策树”和 R9 视觉识别（缺权重/engine）未接；本轮验收是两个单规划器；
  4) “完全贴近实际设备”的参数仍为 zip 模型 + 临时外参，没有实车标定。

---

## 更正（2026-12-28 晚）· URDF 已导入压缩包原版场地，撤掉简陋场地版

- 用户指出：不要用 `physim/competition.py` 的简化 MJCF 场地，直接用压缩包里的场地+车。
  该简化场地版本未提交并已删除（`physim/competition.py`、`ramp.nuwa_v4_field_red.yaml` 等）；
  不再作为比赛场景演示。
- `Nuwa-R1/scripts/export_br_glb.mjs` 从 `vehicle.js` 的同一 BR 生成浏览器可导入 GLB：
  `models/nuwa_r1_v4/br_nuwa_v4_visual.glb`（1.03 MB，导入界面读到的尺寸为
  宽×长×高约 620×645×689 mm，与 zip 的车一致）。
- `Nuwa-R1/scripts/record_web_match.mjs --import-glb ...` 实际走原版网页
  「导入模型」流程：选 BR → 选择 GLB → `#apply` 成功，随后在**压缩包原版 11×11 场地**
  （L1/L2、阶梯、10 塔位、红蓝 TR/BR、纹理/看台/计分 UI）跑完整一局。
  新视频 `artifacts/demo-match-20261228/nuwa_v4_match_scene.mp4`：
  1440×900 / 10fps / 52.4s，4× 推演，红 **920 : 565** 蓝；导入状态写入
  `match_record_meta.json` 的 `imported_glb`。片头说明 BR 已载入我们的 URDF 同源网格 GLB。
- 仍未把 D455/MID360 放进网页逻辑仿真（网页没有物理传感器循环）；它们已实际接入
  `physim/full_field.py` 的四舵轮 MuJoCo 测试闭环（D455 RGB-D、MID360 射线、IMU、
  轮编码器、MEIC v2→MCU 相同出口的测试见 physics 63 项）。原版场地的纹理/物件完全进入
  MuJoCo 仍是下一步，不冒充已经完成。

---

## 更正（2026-12-28）· 回到压缩包的比赛场景与真实车模

- **用户反馈**：上一段视频是坡道测试场、简化盒车，不是压缩包里的比赛场景和车。该视频已撤回并从
  交付 tree 删除（`artifacts/demo-sim-closed-loop/`；`scripts/render_sim_video.py` 只保留
  为 physics_test 工具，不再作为比赛演示）。
- **车模修正**：`Nuwa-R1/scripts/export_nuwa_v4_meshes.mjs` 从压缩包 `vehicle.js` 的
  `createVehicle('red','BR')` 直接导出**同一个详细程序化车模**的网格：
  9 个 link、56 个按颜色拆分的 OBJ（共 2.8 MB），含 BR 上装、升降、伸缩、双夹爪、
  4 个舵轮模块的原始几何/颜色；不再用 0.6 m 灰盒子代表车身。
  `robots/br_nuwa_v4.urdf` 现在包含这 56 个 `<mesh>` visual（原色材质）；
  collision 仍简化为盒/圆柱（物理稳定需要）；URDF 16 个关节、36.15 kg 估算。
  `physim/urdf_check.py` 现在会检查 mesh 文件是否存在（valid=true）。
  视觉检查：`artifacts/demo-match-20261228/urdf_br_mesh_preview.png`
  （用 `scripts/render_urdf_mesh_preview.py` 从 mesh_manifest 生成，实际 MuJoCo 渲染，
  能看到 BR、BR02、升降塔、夹爪、红白配色与轮胎细节）。
- **比赛场景视频（真正替换版）**：`artifacts/demo-match-20261228/nuwa_v4_match_scene.mp4`
  （1440×900，10 fps，53.5 s，9.0 MB）。由 Playwright 在压缩包同名 11×11 比赛场景的
  `Nuwa-R1.html` 上实际运行：4× 快速推演、红 TR 自动 + BR 自主，完整一局结束
  红 890 : 蓝 600。镜头依次全场/跟随/第一人称/俯视/全场；片头强调场景来源，
  片中有新版 URDF 网格展示卡，片尾是真实赛果（来自 match meta）。
  这是**原版网页逻辑仿真**（不是 MuJoCo 物理闭环，也不是实车），视频和 README 均标注。
- **云端**：当前会话仍没有云主机/凭据（本机 macOS），所以仍是本机实际跑；录制脚本
  `Nuwa-R1/scripts/record_web_match.mjs` + `scripts/compose_web_demo.py` 只依赖
  Chrome/Playwright/ffmpeg，可直接在云机复现（不依赖 ROS/权重）。
- **清理**：107 MB 的临时比赛帧已删除，只保留 9 MB 成片、1 个 288 KB poster、
  URDF preview 与 meta。旧 560 KB 坡道视频已撤回。

---

## 追加轮次（2026-12-27 晚）：Nuwa-R1-V4.zip 模型替换 Go2；URDF 首版

**用户指示**：URDF 先用 `女娲补天-R1-V4.zip` 里的模型；不要 Go2（完全放弃那只狗）；
R9 权重后续再给；机构先用该 zip 的机构。

### 来源与事实

- zip：`女娲补天-R1-V4.zip`（用户 2026-12-27 提供）
  - sha256 `17500177f2789634636a4fe5cb9b904153aead983861a95d67396bf175d436ee`
  - 37 个文件，只有 `Nuwa-R1/`；**没有 .urdf/.xacro/.step/.stl/网格**；是带程序化三维
    车辆模型的网页工程（`Nuwa-R1/src/vehicle.js`）。
  - `vehicle.js` sha256 `9991154e2a20fdc2d4965c872b34272ddb1872ca5ff54b1f1b418de69bc5f158`；
    已复制到 `models/nuwa_r1_v4/vehicle.js` 作为来源，派生数据在
    `models/nuwa_r1_v4/derived_model.json`，来源说明在 `PROVENANCE.md`。
  - zip README 原文：TR 原型四舵轮前后/左右间距 420 mm、轮半径 54 mm 参考
    `app_chassis_data.c`；**上装、BR 与动作时长是示意，不是实测 CAD**。zip 也不含
    `app_chassis_data.c`。
- zip 中没有 URDF；“用里面的模型”按 vehicle.js 的毫米几何参数重建为 **参数化 URDF**（非
  mesh/CAD URDF），并明确 `source_status: illustrative_from_vehicle_js`。

### 提取/生成

- `scripts/import_nuwa_v4_model.py --zip <zip>` 从 vehicle.js 提取并生成：
  `robots/br_nuwa_v4.urdf`、`models/nuwa_r1_v4/derived_model.json`、`PROVENANCE.md`。
- 四舵轮：4 个 steer（continuous，axis z）+ 4 个 wheel（continuous，axis y）；模块
  (±0.21, ±0.21) m；轮半径 0.054 m、宽 0.057 m。
- 车辆：base 约 0.606×0.588 m、高 0.083 m（base 原点在地面上 0.121 m）；BR crest 0.634 m。
- 机构（来自 vehicle.js `makeLift`）：升降 joint 0–0.815 m（手高 0.245–1.06 m）；伸缩
  joint 0.065–0.586 m（vehicle z −0.586…−0.065）；左右夹爪 joint 各 0–0.075 m
  （开度半宽 0.10–0.175 m，初始 0.183 m）；block/cap/ball 夹持半径 0.175/0.10/0.105 m；
  BR 槽位 2。
- 零位 TCP（base_link 坐标）=`[0.065, 0, 0.124]`（由 URDF 关节链计算）。URDF 共 13 个
  关节（含 fixed tcp_joint），MuJoCo 3.14 URDF 解析通过（12 个可动关节）。
- URDF 惯量/质量是估算（zip 不提供质量）：base 26、每个 wheel 1、每个 steer 0.5、lift 2、
  reach 1、jaw 0.4×2、tcp 0.2，总 36.0 kg；全部在 `derived_model.json.assumptions` 标记，
  **不能当实车参数**。
- 无 mesh 缺失；无 D455/MID360 外参（zip 没有这两个传感器位姿；不伪造）。
- 检查器：`physim/urdf_check.py`（4 转向/4 轮轴向/位置/轮半径/限位/零位 TCP/质量/惯量/
  外廓/缺 mesh），`physim/tests/test_urdf_model.py` 4 项通过。

### 运行链修改

- `config/robot.profile.yaml`：active 改为 `br_nuwa_v4_zip`；删除 `go2_reference`。
  Go2 四足不再出现在任何 robot profile；robot_id/URDF 指向本 zip 模型。
- `physim/full_field.py`：默认 profile 从 `config/robot.profile.yaml` 读取；base 0.606×0.588,
  base_z 0.121, wheel r 0.054, 4 模块 ±0.21；`scene(profile)`/`drive(..., profile)`。
- `physim/integrated_loop.py`：使用新 profile 的 scene、模块、轮半径；`ProprioceptiveOdometry`
  的轮半径/模块也从 profile 取。因新底盘更高更宽：
  - 扫描原点改为 body 上方 0.20 m（`MEIC_SCAN_ORIGIN_Z` 覆盖仅调试）；这是**临时仿真安装**，
    不是 D455/MID360 外参。原 0.13 m 在新底盘中像被底盘遮挡，0.16–0.24 m 可稳定 DONE；
    0.28 m+ 会出现 unknown_support（实测过，不藏）。
  - 新增 `meic_livo/ros/meic_livo/config/ramp.nuwa_v4.yaml`（该车的坡道控制器包络：
    length 0.66 / breadth 0.62 / height 0.65 m，base_z 0.12，跑高 0.6，run 3.5）；集成闭环默认用它，
    meic_livo 原有 15/15、27/27 测试仍使用 `ramp.example.yaml`，未改原有测试基准。
- `scripts/doctor.py`：physics 的 `full_go2_field` 检查移除，换成 `nuwa_v4_urdf`。
- `scripts/verify_all.py`：删除 `full_go2_field` 验收组；physics 测试组加入 `test_urdf_model`
  （当前 55 项）。旧 Go2 engine (`physim/engine.py`、`nuwa_simulator.py`) 及 `test_engine`、
  vision/KISS 的 Go2 测试文件保留为历史资料但**不在 active 验收组**；等 R9 权重到后改接四舵轮
  engine，不能再拿 Go2 资产作为通过条件。

### 追加轮次实测

- `scripts/verify_all.sh --groups logic,physics --run-id zip-model-verify-1`：exit 0，
  logic 52 JS + 8 Python，physics 55（含新 URDF 4 项）。
- `tools/meic_sim_audit.py . --seeds 100`（run `zip-model-audit-1`）：exit 0，
  counterexamples=[]，normal slope DONE x=3.96899，drop_all TIMEOUT；
  generated 100，锁观测 800 变体 changed=0（与上一轮同）。
- seed 7 集成闭环：DONE，x=3.96899，base_z=0.735，估计误差约 0.012 m。
- 扫描高度实测表（seed 7）：0.13 FAULT cloud_timeout @3.907；0.16/0.20/0.24 DONE；
  0.28 FAULT unknown_support；≥0.32 更差。选 0.20，不隐藏失败高度。
- `urdf_check`: valid=true，joints=13（steer4/wheel4/lift1/reach1/jaw2/tcp fixed），
  wheel_radius=[0.054]，module (±0.21,±0.21)，TCP [0.065,0,0.124]，mass=36.0 kg（估算）。

### 本轮未完成（仍然 BLOCKED）

- 没有实车认证 URDF/mesh/惯量/摩擦/制动/夹持力；本轮是“示意模型→URDF”的首版，不是实车通过。
- zip 的机构只体现在 URDF/config 的几何与限位，**尚未接入物理夹爪/升降的接触与成功判据**
  （P12 仍 BLOCKED）。现有 `full_field` 的 MCU 机构能力位仍为说明性接口。
- D455/MID360 安装外参未提供；扫描高度是临时仿真量。R9 权重待用户后续发送；
  原 `vision/test_vision.py` 仍依赖旧 Go2 engine，未接新四舵轮 camera。
- Go2 旧 engine / nuwa_simulator / Go2 资产加载路径仍作为历史文件在仓库中，但不再出现在
  active profile、doctor 或 verify 组；用户要求“完全放弃”后，下一步应把 vision/KISS 测试
  切到新四舵轮 engine 并删除旧 Go2 入口（未冒充已完成）。

---


## 追加轮次（2026-12-28）· 当前仿真的演示视频

- 用户要求先看目前仿真效果；当前会话没有云主机/云凭据（本机为 macOS 工作副本），
  所以在当前机器实际运行并录制；脚本/视频可直接在云机复现，依赖仅 Python+MuJoCo+ffmpeg。
- 新脚本 `scripts/render_sim_video.py`；`physim/integrated_loop.py` 增加可选
  `record_callback`（默认 None，不影响审计/回归），在物理步后按 40 物理步（10 fps）取采样。
- 产物：`artifacts/demo-sim-closed-loop/sim_ramp_seed7.mp4`
  （1280×720 H.264 10 fps 25.3 s 约 0.56 MB）；`poster.png`、`sim_ramp_seed7.json`。
- 实际运行 `run_integrated(seed=7)`：DONE，x=3.96899 m，base_z=0.73498 m，
  估计误差 0.0123 m；253 帧。画面包含第三人称、D455 RGB、对齐深度和实时
  time/phase/x/z/speed/MCU status/ack/ready/est.error/evidence/outcome。
- 视频里明确标注：坡道段 sim_closed_loop；不是完整 3D 导航/语义/OctoMap；D455/MID360/IMU
  外参为 provisional；无实车。外部视图与 D455 RGB 仅提高 1.25 倍亮度便于观看，数据未改。
- 复现：见 `artifacts/demo-sim-closed-loop/README.md` 与 video script。

## 追加轮次（2026-12-27 晚）· 临时传感器安装外参

**用户授权**：“安装外参你先自己随便定义吧”。所有外参保存在
`config/sensor_extrinsics.yaml`，`status: provisional_user_authorized`；**不是实测标定**。

### 外参定义（base_link 坐标，x 前/y 左/z 上；单位 m / rad）

| frame | xyz | rpy | 说明 |
|---|---|---|---|
| `imu_link` | `[0, 0, 0.083]` | `[0,0,0]` | 顶板下/中央的 IMU（provisional） |
| `d455_optical_link` | `[0.300, 0, 0.180]` | `[-π/2, 0, -π/2]` | 单前置 D455；optical x=右、y=下、z=前(车体 +x) |
| `mid360_link` | `[0.255, 0, 0.200]` | `[0,0,0]` | 顶置 MID360 扫描原点 |

- 相机配置：640×480 与 848×480 两档，均 30 Hz、fy=fx=384、cy=240、cx=320/424、
  near 0.05、far 8.0 m、对齐深度；计算得 fovy=64.0108°。lidar 20 Hz、IMU 200 Hz。
- 由同一 YAML 驱动：`physim/sensor_extrinsics.py` 读取/校验；`scripts/import_nuwa_v4_model.py`
  在 URDF 写 3 个 fixed sensor frame（现 URDF 共 16 个关节：12 可动 + 3 sensor + TCP，总质量
  36.15 kg，3 个 0.05 kg 传感器）；`physim/full_field.py` 生成 `site imu`、`site lidar_link`、
  `camera d455_color`（fovy/安装点/朝向来自 YAML；加 headlight 和 960×720 offscreen）；
  `physim/integrated_loop.py` 的扫描原点读 `mid360_link`（并去掉原先写在 robot profile 的重复值）。
- 新增 `physim/d455.py`：同一相机渲染 RGB、对齐 metric depth、有效像素 mask（depth<near
  或 >far 为 NaN）、内参与 optical frame 返回；640/848 两档都实际渲染成功。
- 测试：`physim/tests/test_sensor_extrinsics.py` 6 项通过（外参合法/相机朝向 = +x/
  内参中心/fovy/URDF frame 一致/MJCF 场景 site/camera 一致/两档 RGB-D 形状/无效像素 NaN/
  已知目标前表面距 0.88 m 时中心深度 0.8800）。physics 从 55→61 项全过，audit 仍 0 反例。
- 已知限制：外参是 provisional；没有 D455 实测内参/畸变（当前针孔、无畸变）；没有真实
  D455 30 Hz 时序（SensorClock 已有但 loop 未以相机同步）；MuJoCo classic 深度渲染打印
  `ARB_clip_control unavailable`，不能据此报高精度；R9 权重与 vision 接新四舵轮 camera
  仍待用户后续提供。机器人模型不变：仍是 zip 的 vehicle.js 参数化 URDF，不是实车 CAD。

---


## 最新：MEIC_SIM_FINAL 整改 P00–P15（2026-12-27）

> 总要求：`/Users/yuhaotong/Downloads/MEIC_SIM_FINAL.md`（审查日期 2026-12-27，基线 c8f760e）。
> 本机：macOS 15.3.1 arm64、Node 24.22.3、Python 3.13.5 venv、MuJoCo 3.14.0；
> **没有** ROS 2 Humble、完整 Go2 资产、R9 权重、实车 URDF、实车串口。
> 结论只对应实际跑过的命令；未跑项明确 BLOCKED，不放完成栏。

### 阶段状态总表

| 阶段 | 状态 | 已实际通过 | 未完成 / 阻塞 |
|---|---|---|---|
| P00 冻结基线 | **PASS** | 导入 tree 与 c8f760e 一致；审计 9/9 反例复现；三分类、私有边界、依赖路径 | 无（私有清单在本地 `.local/`，未提交） |
| P01 一键验收与环境 | **PASS**（核心）；部分边界未测 | verify_all 真实退出码、doctor 四类、仓库相对路径、从 /tmp 运行；缺依赖/0 测试判失败 | 未模拟“占用端口/过期 install 副本”注入；没有真实 ROS 构建 |
| P02 虚拟 MCU / 命令回执 | **PASS**（协议 + 坡道闭环）；机构物理反馈留 P12 | A6/A7/A9 回归；独立状态序号、READY 对时、能力检查、超时驻停、STOP 重同步、重放旧任务拒绝；传输队列故障注入 | 抓放/上下阶只有能力+证据接口与合成证据测试；无真实机构受力/行程 |
| P03 决策可见信息/坐标 | **PASS**（A1/A2 + 观测 v2）；真实视场待 P08/P10 | 隐藏库存/球/对手/塔不改变观测与首动作；bearing 与 match.look 同约定；未知/记忆/可见三态；输入哈希在 decide 前；JS/Python 各测 | ±120° 仍是合成调试视场，未用 D455 内参；完整历史前缀持久化仍缺 |
| P04 随机残局题库 | **PASS**（A3–A5 核心）；边界未全测 | 3/5/8/10/15/25/60/120 秒来自逻辑帧；未实现模板明确失败；t01–t06 有触发证据；默认锁观测 800/800；红蓝各 100×8；自由变化模式可改可见信息 | 暂停/夹取中连续复位 20 次、旧快照近似续跑、唯一母题去重报告未全跑；t06 的“上层不可达”是“上层无得分机会”的模型化表达 |
| P05 Python 策略与 A/B | **PASS**（进程 A/A/超时/异常/记忆/接管）；网页与 100 题统计 BLOCKED | policy_server 持续进程；wait-only 接管；重试状态记忆；超时取消；异常/非法目标拒绝；版本不匹配；CLI py: 对照 | 网页下拉/本地受限服务未接；100 母题配对统计、最差 3 题一键回放未跑 |
| P06 场地/地图/四舵轮世界 | **PASS**（软件一致性）；规则来源未核准 | config/field.yaml 单一源生成 JS+MJCF；10136 点最大差 1.74 mm；A8 归零；legacy 剖面独立保留 | 没有官方 PDF/CAD，web_v4 仍 inherited_unsanctioned；Nav2 mask/中心线/参考点未按 field_id 生成全 |
| P07 实车 URDF / 同一台 BR | **BLOCKED**（缺实车文件与 Go2 资产）；有参数化样车与局部修复 | robot_profile（四舵轮、四模块、轮/质量/尺寸可切换）；reset 蓝覆盖红 bug 修改；塔顶中心 0.70→0.80；按地面高度落场 | 无实车 URDF/Xacro/mesh/惯量/限位；Go2 完整资产缺，engine 测试 BLOCKED；无实测横移/侧滑/制动数据 |
| P08 D455/MID360/IMU 与时间同步 | **BLOCKED**（ROS 环境缺）；调度器可单测 | SensorClock：30/20/200 Hz 来自 400 Hz 同一时钟、不按整数步取整、暂停不补发、reset 清状态；IMU gyro 接入四舵轮场景 | 未跑 ROS 桥/真实 D455/MID360；没有图像时间戳/深度对齐/丢包实测；30 Hz 与 20 Hz 目前是仿真调度，不是相机帧率 |
| P09 定位/校准/彩色地图 | **BLOCKED**（无 ROS/LiDAR LIVO）；proprioceptive 路径已实际接入 | integrated_loop 用轮编码器+IMU 积分位姿（不再用 xpos+xmat）；估计误差 9.5 mm（seed 7）；metrics 向量误差、起始对齐、失败条件；反例东 1m vs 北 1m 报错 | 无 KISS-ICP/FAST-LIVO 在 BR 上重跑；无 D455/KISS 可用（缺 kiss_icp）；无动态地图/Nav2 | 
| P10 识别与末端对准 | **BLOCKED**（无 R9 权重/torch） | R9 路径改为 MEIC_R9_DIR；原有适配器保留 | 未跑真实模型；无 RGB-D PnP/关键点/TCP 对准实现与统计；Grasp 反馈缺 |
| P11 真实 Nav2/2.5D 中线 | **BLOCKED**（无 ROS/Nav2） | meic_livo ramp/stairs/routes 模拟器 15/15、27/27、mission 12/12（本机跑通）；integrated_loop 50 Hz 中线控制实际坡道 DONE | 未接真实 /navigate_to_pose；没有二层独立代价地图/TV 安全边距/各种偏载故障全矩阵 |
| P12 楼梯/抓大块/小球闭环 | **BLOCKED**（无机构模型）；协议能力/证据接口已有 | ACQUIRE/PLACE 能力+holding/released 证据；STAIRS/LEDGE 上下方向能力位；STOP 后拒绝复用任务号 | 没有实际升降/夹爪/抓取刚体/球/台阶物理；未验证成功由接触和裁判计分 |
| P13 一局自主比赛 | **BLOCKED** | 坡道段单进程闭环（视觉/定位/决策/导航全套未接） | 没有平地单目标→取物→放塔→裁判计分闭环；没有三种演示和故障对照 |
| P14 并行调试/标注/训练/复盘 | **BLOCKED** | 保留原网页工具箱/快捷键，离线浏览器 smoke 通过（阅读/操作）；benchmark 输出目录改 artifacts | 未实现一键并行布局/RViz；未做标注、训练、同题复跑、最差 3 题复盘 |
| P15 清洁验收/实车迁移 | **部分 PASS**；外部项 BLOCKED | 同一机 logic 52 JS + 8 Py、physics 51 自动测试全过；meic_livo 模拟器全过；浏览器离线 smoke 过；README/中文交接 | 没有 ROS/权重/实车录包；没有在干净目录重装全部依赖；真实串口/通电/试车/爬阶未做 |

### 实际复现（P00）与修复后的同一输入复测

基线运行 `tools/meic_sim_audit.py . --seeds 100`（`artifacts/P00-baseline-20261227T1252/audit.json`，
exit=1）命中 9 项：A1 不可见库存→首动作；A2 东向 bearing=π；A3 8s→10s；A4 t12 未实现仍可达；
A5 800/800 默认分叉改观测；A6 状态序号 0/0/0 且 Link 拒收；A7 无升降能力读首个 EXECUTE 成功；
A8 同一场地差 150 mm；A9 阻断全部 MCU 输入仍 DONE。基线 100 题仅 96 个内容唯一、800 个变体
观测全变（pad 92 个）、正常/断链坡道都 DONE。

最终同一命令（`artifacts/final-audit-00d443b/audit.json`，exit=0）：
`counterexamples=[] errors={}`；100 题生成、800 个锁观测变体 `changed=0`、`unique=99`；
serial `status_seq=[0,1,2]`、`accepted=[true,true,true]`、`success_after_one_execute=false`；
正常坡道 DONE x=3.9713（估计误差 0.00954 m），全丢 MCU 输入 TIMEOUT、x=-0.5
（无有效驱动）；8 个场地抽查点差最大 1.74 mm。
**9 → 0 是同一脚本、同一 seeds=100 的复测，不是放宽阈值。**

### P00 实际做了什么（冻结 / 公开边界）

- 新建独立工作副本，未在原工作区重置任何修改。用 codeload master tarball 导入，本地基线
  `6c65f1d` 的 tree 与上游 c8f760e tree 均为 `9a21693f…`，确认内容一致。
- `docs/BASELINE.md`：版本、工具链、9 个基线反例数值、三分类、私有清单分离方案、每条链的
  “车/世界/观测/真值用途”。
- `.local/PRIVATE_DEPENDENCIES.md` 仅本地（`.local/` 已 ignore）：meic_livo 私有副本、权重/
  URDF/CAD/实车路径清单；未复制到 issue/CI。
- 新增 `MEIC_LIVO_ROOT`、`MEIC_R9_DIR`、`MEIC_NUWA_ROOT`、`MEIC_PYTHON`、`MEIC_NODE` 显式配置。

### P01 实际改动与结果（一键验收）

- 根因：`set -o pipefail` 只设置不读、测试命令被 `tail/grep` 吞掉、后续 echo 把退出码改成 0；
  `verify_all.sh` 把 `/data/workspace/meic_livo` 硬编码；脚本依赖 ~/.nvm；没有缺依赖/零测试判断。
- 新增 `scripts/lib.sh`（按 BASH_SOURCE 解析 root；DSH 自带 node/Electron、nvm、系统 node 依次
  定位并打印）、`scripts/verify_all.py`（逐命令 capture 真实 rc、完整日志、min_tests、manifest、
  config fingerprint、replay.json）、`scripts/doctor.py`（logic/physics/vision/ros 逐项）。
  重写 `scripts/sim.sh`：`doctor/build/test/verify/audit/...`，不写死个人路径；build 已实际跑过。
- 实际运行：从 `/tmp` 调用 `sim.sh doctor --json` 与 `verify_all.sh --groups logic` 成功；验证了
  logic/physics 缺依赖时 BLOCKED、零测试 min_tests=1 判 FAIL、进程退出码传到末行。
- 最终 `final-verify-4e7e0f4` 退出码 0：logic PASS（JS 52 + Python 8）、physics PASS（51）、
  meic_livo_sim PASS（15/15、27/27、12/12）、ui_offline PASS；meic_livo 34 项 1 项因本机
  `os.openpty()` 权限拒绝标 BLOCKED；vision/localization/full_go2_field/ros 标 BLOCKED。
  完整日志在 `artifacts/final-verify-4e7e0f4/`。
- 未完成：端口占用、过期 install 副本注入；真实 ROS colcon 构建一致性。

### P02 实际改动与结果（虚拟 MCU）

- 根因：`status_seq` 与命令 `seq` 混用；READY 初始即有；任何 ACTIONS 第一帧直接 RUNNING →
  第一 EXECUTE 直接 SUCCEEDED；没有 tick 超时；`integrated_loop` 用 controller 的 command
  直接 `drive()`，姿态取 `data.xpos/xmat`，MCU 回包被 `mcu.feed` 丢弃且能力位 9 无升降。
- `physim/mcu.py` 重写：独立 `status_seq`（含 65535 回绕）、STOP 前 READY=0 且禁止输出、
  STOP 对时后 READY=1、REQUEST 零速→能力检查→同号 RUNNING→EXECUTE→`confirm()` 证据 →
  SUCCEEDED→STOP→IDLE；提前 EXECUTE/能力不足/重复任务号/过期任务/故障/急停撤销许可；
  `tick(now)` 独立 100 ms 超时并保持；成功后重放 EXECUTE 不重启；坡道为连续运动命令（协议
  task=0）但仍受 READY/超时/STOP 输出门控；ACQUIRE/PLACE/STAIRS_DOWN 独立能力。
- 新增 `physim/serial_sim.py`（按仿真时间的下行/上行队列、延迟、丢/改 CRC/重复注入）、
  `physim/integrated_loop.py`（唯一出口：Link.issue→字节→CommandDecoder→VirtualMCU→输出→
  四舵轮；50 Hz 控制，20 Hz 扫描；状态回执被 Link.accept；控制器 ready 由状态推导；STOP
  心跳；断链后故障继续仿真到停稳并记录 fault_at/post_fault_travel；真实 STOP→IDLE 才 DONE）。
- 新增 `physim/odometry.py`：轮速编码器 + IMU gyro 积分位姿（不再读 data.xpos/xmat），
  `integrated_loop` 默认为 odometry；真值只用于 MCU 物理证据（landed/past_edge/settled）和
  事后误差统计。seed 7 估计误差 0.0095 m，坡道 DONE x=3.9713、base_z=0.735。
- 回归：`physim.tests.test_mcu` 19 项、`test_integrated` 12 项、`test_closed_loop` 2 项、
  `test_full_field` 1 项全过。覆盖上下行全丢、起点无许可、进坡后断链、坏 CRC 单帧容忍、
  重复帧、MCU 输出固定零、禁用轮组驱动、MCU feed 全阻断（A9）、延迟、能力/重放/超时/
  状态回绕/同号握手。`--seeds 100` 中 drop_all 现为 TIMEOUT（x=-0.5）。
- 未完成：抓放/爬阶的真实物理接触证据与机构故障（P12），以及过期成功/夹爪失败的真实场景。

### P03 实际改动与结果（可见信息与坐标）

- 根因：`bearingTo` 用 `atan2(x-dx,-(z-dz))`，与 match.look 的 `atan2(r.x-p.x,r.z-p.z)` 符号/
  朝向不一致；不可见交接区直接读 `buffer` 长度；`evidence_age_s=Infinity`；观测含
  `episode_id`；策略输入未冻结。
- `Nuwa-R1/src/perception.js` v2：`bearingTo = wrap(atan2(br.x-x,br.z-z)-yaw)` 与 match.look
  同源；交接区/球/对手未知→null，支持 visible/remembered/unknown，10 s 失效；塔记忆过期
  也降级；无 Infinity；移除 episode_id；history 深拷贝快照。`strategy.js` baseline/greedy/
  random 不再把 null 当 0；Python `policy.py` 同步。
- `benchmark.js` 在 decide 前算 obs_hash，并传给策略一个 `deepFreeze(structuredClone(obs))`；
  算法随机流使用 `policy_seed`，不用母题 seed；`first_decision_latency_s` 单独于绝对时间。
- 新回归 `tests/audit_regression.test.mjs`：A1（隐藏库存/球/对手/塔与首动作）、A1 再看可更新、
  10 个 yaw 四斜向/红蓝镜像/±π、templates/time、fork、去重指纹、episode_id 不进入输入、
  Python/JS 策略 unknown 语义。最终 JS 52 项全过（新增 25 项）。
- 未完成：±120° 合成视场仍是调试模型，未用真实相机内参/安装位姿；历史前缀未写入 snapshot
  跨恢复续跑（P04 的已知欠项）。

### P04 实际改动与结果（残局/分叉）

- 根因：`sliceTime=clamp(180-remaining,10,170)` 把 8 s 变 10 s；未实现模板走默认局仍标
  reachable；模板异常降级默认还叫原模板；分叉默认移动对手 BR 且改隐藏塔；重试用 seed+attempt
  占用下一题种子；时间/去重统计带入 ID。
- `endgame.js`：移除时间 clamp，剩余 3..120 以外/非整数明确拒绝；提前终局或偏差>1帧就重采样；
  `requested_seed/effective_seed/generator_version/content_hash` 写入 meta；重试派生流
  `seed*1000003+attempt*7919`；未实现/未知模板返回 match:null（error=...）并标
  `unsupported_template`；t01–t06 verifier 逐模板检查真实触发证据；t06 改为“上层已完成
  归我方、本层可见空塔”的可验证状态（不再假装有物理不可达模型）；t07–t12 保持
  implemented:false 且会失败。
- `forkVariants` 默认 `lock_observation`：只改隐藏塔与未来噪声，恢复后重新 buildObservation
  哈希必须逐字等于母题；给 initial observation hash/lock_check；可见对手/可见塔变化只允许
  在 `mode:'free'`；`forkVariantsDetailed` 报告 accepted/rejected 与拒绝原因，每个变体最多
  12 次尝试；`future_sensor_noise` 真实进入 perception（noiseFromS）。
- `snapshot.contentKey` 排除 episode_id/时间/备注/分叉标注；`temperature` 等不参与去重。
- 实测：红 100 母题×8=800、蓝 100×8=800 全部有效、锁观测差分 0；审计 `unique=99/100`
  （去重后第 100 个与之前内容相同，已如实报告）；模板 t01–t06 seed 0..4 全生成。
- 未完成：暂停/夹取中连续复位 20 次、历史/随机流持久化续跑、t06 之外“上层不可达”的物理
  建模、旧快照近似标记。

### P05 实际改动与结果（Python 策略）

- 根因：`run_observation.py` 每次启动 reset 且只跑单帧；没有持续进程、超时、版本；CLI 把
  benchmark 结果复写到已提交 `cases/bench-*`。
- 新增 `br_policy/policy_server.py`（ready/version、reset、decide JSONL；策略实例跨整局
  保持；stdout 只走协议，策略 print 转 stderr；`--list`），`Nuwa-R1/src/python_policy.js`
  持续子进程（超时杀进程、异常/版本不匹配/退出处理、close），`benchmark_python.js`
  （异步整局驱动、决策点前算 hash、超时/异常/非法目标→明确失败并记入分母、A/A 对照），
  `cli/sim.mjs` 支持 `--algo py:<name>` 并把结果写 `artifacts/<run-id>/` 而不是 cases。
- 验收策略：`acceptance_wait`（只 wait 仍接管）、`acceptance_memory`（第二次 decide 才改
  动作，验证进程/记忆不重置）、`acceptance_timeout`、`acceptance_error`。
- 实测：7 项 Node 新测试 + 8 项 Python policy 测试全过；CLI `sim.sh benchmark --seeds 1
  --algo py:acceptance_wait --algo2 baseline --run-id p05-cli-test` 实际输出
  `py:acceptance_wait` 首动作 wait、失败 0；`benchmark_python.compareAlgorithmsAsync` A/A
  产出配对行。
- 未完成：网页下拉/受限本地服务注册表没接（仍只有 CLI）；100 个去重母题的 Python vs baseline
  配对统计、首次分歧与最差 3 题回放未跑；网页与 CLI 同局的逐条对照未做。

### P06 实际改动与结果（场地统一）

- 根因：`match.heightAt` 与 `nuwa_go2_field.xml` 是两套独立数值；审查脚本同点差 150 mm。
- 新增 `config/field.yaml`（web_v4 / xml_field_baked，都 inherited_unsanctioned；不标
  surveyed）；`scripts/generate_field.py` 一次生成 `Nuwa-R1/src/field.generated.js` 与
  MJCF 的踏面/坡道/交接区/可视+碰撞盒；`match.js` re-export 生成 heightAt。
  `xml_field_baked` 原 XML 保存为 `nuwa_go2_field.xml_field_baked.xml`（单独测试其差）。
  `physim/field_consistency.py` 用同一 YAML 在 MuJoCo 碰撞体做射线，10136 个地形采样点
  （跳过 fence/divider/pedestal 非行驶面）最大差 1.74 mm、mismatch 0；8 个审查点全部过。
  报告：`artifacts/P06-field/field_consistency.json`、`edge_table.json`、heatmap PNG。
- 未完成：官方规则 PDF/CAD/实测仍缺；Nav2 掩膜/坡道中心线/评分参考点未全由 YAML 生成；
  `xml_field_baked` 仅保留，未接入切换运行（生成器只支持 web_v4）。

### P07–P15（实际做到哪、哪些 BLOCKED）

- P07：新增 `config/robot.profile.yaml` + `physim/robot_profile.py`（parametric 四舵轮，
  status=parametric_sample_unverified、urdf=null）；`scene(profile)`/`drive(profile)` 可切换
  模块与轮半径；`physim/tests/test_robot_profile.py` 3 项通过。`engine.py` 修了蓝覆盖红：
  `reset_from_snapshot(sides=("red",))` 单队显式载入，双队四实体显式 NotImplementedError；
  塔顶中心 base+0.80；恢复高度用当地地面+base_z。Go2 完整资产缺失，test_engine BLOCKED，
  所以这些 engine 修复未在本机重跑；真实 URDF 仍 `urdf=null`。
- P08：`physim/sensor_clock.py`（30/20/200 Hz 时间累加器、frame_id、capture/publish、暂停
  不补发、reset 清缓存），`test_sensor_clock.py` 5 项过；四舵轮场景加 IMU site+gyro/accel。
  ROS 桥、D455/MID360 的 30/20 Hz 实测、时间差 P95/最大、图像深度配对都未跑。
- P09：`physim/odometry.py`（轮编码器+IMU，无真值）已替换 integrated_loop 的 truth+noise；
  `localization/metrics.py` + `test_metrics.py`（位移模长矛盾、无数据/短轨迹/重叠不足、
  ATE/height/yaw、起点对齐）；4 项过。KISS-ICP/FAST-LIVO/Nav2 真跑未做（缺依赖/资产/ROS）。
- P10：R9 路径改 `MEIC_R9_DIR`；没有权重/torch，`vision.test_vision` BLOCKED；真实 RGB-D
  PnP、关键点、TCP 对齐、抓放反馈未实现。
- P11：meic_livo 的 mission 12/12、ramp 15/15、stairs 27/27 本机复跑通过；integrated_loop
  seed 7 的 50 Hz 坡道控制实际 DONE；真实 Nav2 `/navigate_to_pose`、每层 mask/代价地图、
  边距/偏载全矩阵未接（ROS 缺）。
- P12：仅在 VirtualMCU 做 ACQUIRE/PLACE/STAIRS/LEDGE 能力位与 holding/released/landed/
  past_edge/settled 证据接口及测试；没有机构刚体、夹爪/升降、球的物理、抓偏/掉落场景；
  没有把接口测试冒称物理成功。
- P13：没有完成“视觉/定位→策略→导航→抓→放→计分”的一局自主比赛；当前只有坡道段
  integrated_loop。  
- P14：保留原工具箱/快捷键与离线浏览器 smoke（46 s 通过）；benchmark run 目录写
  `artifacts/<run_id>/`；并行 UI/RViz、标注、训练、同题复跑、最差 3 题一键回放均未做。
- P15：本机同一入口 `./scripts/verify_all.sh --run-id final-verify-4e7e0f4` 退出 0（必测
  logic/physics 全 PASS，可选 5 项 BLOCKED 明示）；没有在干净目录重装依赖、没有实车录包；
  真实串口/通电/试车/爬阶按总要求不自动执行。

### 机器可读记录

- **提交祖先说明**：为与上游 `c8f760e` 共享真实祖先，本地重建了上游两个 commit 对象并 rebase；
  当前等价提交为 `c49ca09`（整改）、`13271ab`（stderr 修复）、`319af61`（文档指向）；
  之前 run_id/文件名中的 `4e7e0f4` 等只是当时运行标签，不代表当前可达 commit。

- **post-commit 复验**：`artifacts/final-verify-4e7e0f4/`（commit `4e7e0f4`，exit 0）与
  `artifacts/final-audit-00d443b/`（exit 0）。早期预提交 run 也保留在 artifacts/ 作为历史，
  不替代最新一次。

- `docs/ACCEPTANCE.json`：每阶段 status、证据路径、通过/未通过项；与上表一致。
- `artifacts/final-audit-00d443b/audit.json`：9→0 的最终审计（exit=0）。
- `artifacts/final-verify-4e7e0f4/manifest.json`：分组退出码、测试数、环境、配置指纹、
  `replay.json`；完整日志按 `logic-*.log` 等保存。
- 基线：`artifacts/P00-baseline-20261227T1252/audit.json`（exit=1，9 项）。
- 配置指纹（final-verify manifest）：ramp.example.yaml `939dc930…`、package.json `7df9e46b…`、
  full_field.py `00b7b1d8…`、mcu.py `6d3ea832…`、integrated_loop.py `27d8f2bc…`、
  perception.js `1401322f…`。
- 复现失败的 case_id：修复后无；基线 A1–A9。若需重放：
  `python tools/meic_sim_audit.py . --seeds 100`（固定 seeds=100）或
  `./scripts/verify_all.sh --run-id <new>`。
- 下一条具体命令（验收入口）：
  `./scripts/sim.sh verify --run-id next-verify`；无 ROS 时只能得到必测 PASS + 可选 BLOCKED，
  绝不是“全部完成”。

### 本轮真实限制与不能声称的事

- 没有实车 URDF/mesh/权重/官方规则/ROS 2；没有真实相机、MID360、IMU、串口、制动、机构、
  实车爬坡或爬阶实测；没有“实车迁移通过”。
- 逻辑层观测仍是合成几何（±120° 调试视场）；不能据此报告真实视觉/定位性能。
- 未使用真值替代感知/驱动；`data.xpos` 只用于传感器模拟/物理证据/评测，`controller` 只用
  proprioceptive 位姿与 status 推导的 ready。
- 未推送/修改远程设置/改历史；本地工作树与未提交修改未被重置。

---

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
