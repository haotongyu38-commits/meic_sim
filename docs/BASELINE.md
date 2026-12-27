# P00 基线冻结、公开边界与依赖（2026-12-27）

> 总要求：`/Users/yuhaotong/Downloads/MEIC_SIM_FINAL.md`（审查日期 2026-12-27，对应上游
> `c8f760e`）。本文件只记录实际执行结果，不把“代码存在”写成“已经接通”。

## 1. 工作副本与版本

| 项 | 实际值 |
|---|---|
| 上游仓库 | `haotongyu38-commits/meic_sim`，`master` |
| 上游 HEAD | `c8f760ecd73e87afabb420645ff7242edd390da2` |
| 上游 tree | `9a21693f8cdcd6e39f5940552f1565afdec90a0a` |
| 本地导入 | `/Users/yuhaotong/Documents/deepseek-harness/default-workspace/meic_sim`（新建独立目录；未发现可复用的本地 meic_sim 副本，未改用户其它目录） |
| 本地导入 commit | `6c65f1dfda0ca88cac831bb74e97c2dbe79a04dd`（`baseline: import c8f760e from GitHub`，tree 与上游一致） |
| 整改分支 | `audit/p00-p15-20261227`（不覆盖 master、不改写历史） |
| 本机平台 | macOS 15.3.1 arm64（Darwin 24.3.0）；**不是**目标 Ubuntu 22.04 / ROS 2 Humble |

获取方式：环境里 `github.com` 直连超时（HTTP2 framing / connect timeout），
`api.github.com` 与 `codeload.github.com` 可用；用 codeload master tarball 解出后
`git init`、提交基线，并核对 `git rev-parse HEAD^{tree}` 与 GitHub API 的 tree
完全一致。远程分支没有修改。

### 2. 本机实际工具链

| 项 | 值 | 说明 |
|---|---|---|
| node | v24.22.3 | 本机 PATH 无 node；用 DSH 随附 Electron `ELECTRON_RUN_AS_NODE=1` 或 DSH runtime 的 node。`scripts/lib.sh` 会自动定位并打印 |
| python（验收 venv） | Python 3.13.5 | `/Users/yuhaotong/Documents/deepseek-harness/default-workspace/.venv-meic`，仓库内 `.venv` 是本地软链（未提交） |
| mujoco | 3.14.0 | 与审查脚本相同；3.3.7 的 `mj_multiRay` normal 参数差异仍在 `meic_livo/sim/ramp_mujoco.py` 兼容写法中 |
| numpy / PyYAML / Pillow | 2.4.6 / 6.0.5 / 13.0.0 | numpy 固定 <2.5 以匹配本机 scipy |
| Nuwa-R1 依赖 | 18 个包 | pnpm 11.28.5（DSH runtime 自带）安装成功 |

## 3. 实际复现（同一输入，基线）

命令（在独立副本中）：

```bash
cd <repo>
PATH="<node所在目录>:$PATH" py=<venv>/bin/python
$py tools/meic_sim_audit.py . --seeds 100 > artifacts/P00-baseline-20261227T1252/audit.json
# 退出码 1，9 个 counterexamples，errors 为空
```

基线实测（证据：`artifacts/P00-baseline-20261227T1252/audit.json`）：

| 编号 | 基线现象 | 基线数值 |
|---|---|---|
| A1 | 交接区不可见时两库存变体观测不同、首动作 wait→load | blocks 0 vs 1；visible false |
| A2 | 朝东看正东目标 bearing=π（match.look=-π/2） | bearing 3.1416，visible false |
| A3 | 请求 8 秒残局实际 10 秒 | actual 10，wanted 8 |
| A4 | t12 未实现仍 reachable=slice_of_legal_match | implemented false |
| A5 | 800 个默认分叉 800 个初始观测变化 | changed 800，padChanged 92 |
| A6 | 连续 STOP 的 STATUS 序号 0/0/0，Link 只接受第一帧 | status_seq [0,0,0]，accepted [true,false,false] |
| A7 | 无升降能力却首个 EXECUTE 就 SUCCEEDED，仍输出前进 | lift_capable false，success true，output 0.1 |
| A8 | 同一场点 JS/XML 高度差 150 mm | 最大 delta 150.0 mm |
| A9 | 阻断 VirtualMCU.feed 全部 8154 次输入仍 DONE | drop_all DONE，x≈3.980469 |

另：基线 `generated.unique=96/100`，`retried=3`，`logic_comparison.same_first_rate=0.89`；
`slope.normal` DONE 且 `drop_all` DONE；`field` 8 点抽查最大差 150 mm。

复现脚本副本：`tools/meic_sim_audit.py`（用户提供版本，未改逻辑）。
基线证据目录还保存了 `audit.json`、`audit.stderr`、`audit_script.py` 与事后补齐的
`manifest.json`（事后补记录写明 `recorded_after_run=true`，不伪装成机器自动生成）。

## 4. 三类任务盘点

### 4.1 已有且可复用（本轮实测确认）

- Nuwa-R1 逻辑层 / 残局 / snapshot / benchmark（JS 测试 27→51，全部通过）。
- 内置 `meic_livo`：MEIC v2 协议（与 C/Python 向量逐字节一致）、路线/坡道/阶梯/任务
  模拟器（`mission_sim.py`、`ramp_mujoco.py --trials 0`、`stairs_sim.py` 本机均退出 0）。
- 四舵轮参数化样车 `physim/full_field.py`：`test_full_field` 已验证开环爬坡；
  `integrated_loop.py` 的坡道闭环已改为 MEIC v2 唯一出口 + 独立 MCU tick。
- R9 视觉适配器、KISS-ICP 测试、FAST-LIVO 配置：源码存在；本轮因缺依赖/权重/ROS 未重跑。

### 4.2 代码存在但没有接通（基线）

- `verify_all.sh` 用 `tail/grep` 截断、无 pipefail 终止语义，失败仍打印全部完成并返回 0。
- `integrated_loop.py` 直接吃 controller command，姿态来自 `data.xpos/xmat`；MCU 回包被丢弃。
- 网页 `sim_closed_loop` 并不存在：逻辑 Match 的到达/抓放仍是定时任务，不是物理闭环。
- `physim/engine.py` 的 Go2 场地只打包了 3 个文件；Go2 网格、onxx、完整场资产缺失。
- 视觉、FAST-LIVO、Nav2、ROS 桥在本机没有可运行环境。

### 4.3 确实未做 / 缺外部资料

- 实车 URDF/Xacro、mesh、惯量、关节限位、真实 D455 内参和安装 TF、MID360/IMU 实测标定。
- 用户的实际 TensorRT 识别模型/权重与真实任务入口。
- 官方比赛规则 PDF、场地 CAD/实测剖面（现有 web_v4 与 xml_field_baked 都未经核准）。
- 真实串口、制动、升降、夹具行程/力反馈与实车爬阶。

## 5. 公开范围与私有依赖清单（本地，不提交）

- 公开仓库包含 `meic_livo` 全量源码、协议头、固件参考、CAD/模型路径、控制/说明文档。
- `meic_livo/ros/meic_livo/meic_livo/protocol.py` 的 Git blob：
  `2623e298ac39bfa709b0eb453a3932f3d5ee6f19`（与审查报告一致）。
- `firmware/meic_v2.h` blob：`fab10249160a292f0483a536c81e05f28987ccd1`。
- 本地私有清单（含个人路径、私有仓库名和模型位置，**不提交**）：
  `.local/PRIVATE_DEPENDENCIES.md`（`.local/` 已加入 `.gitignore`）。
- 分离方案：
  1. 公开接口层保留 `meic_livo.protocol` 的协议定义、测试向量与 `docs/SERIAL.md` 的接口；
  2. 控制/导航/策略实现与内部标定放入私有包，用显式 `meic_livo` 版本/接口契约引用；
  3. 私有路径只通过 `MEIC_LIVO_ROOT`、`MEIC_R9_DIR`、`MEIC_NUWA_ROOT` 等显式配置注入，
     默认使用仓库内置；
  4. 不把私有源码、模型、CAD、个人路径复制到公开 issue / CI；仓库可见性由所有者自行决定，
     本轮不改远程设置、不删历史。
  5. 文档中的 `web_v4`/`xml_field_baked` 都标记 `inherited_unsanctioned`，不是实测值。

## 6. 每条运行链的“车 / 世界 / 观测”来源

| 运行链 | 车 | 世界 | 控制器观测 | 真值用途 |
|---|---|---|---|---|
| JS 逻辑残局/策略 | Nuwa-R1 逻辑 `Match`（合成实体） | `match.js` 几何 | `perception.js` 合成观测（±120° 调试模型） | 仅生成/裁判/离线评测 |
| 四舵轮坡道闭环 | `full_field.py` 参数化四舵轮（不是实车） | 同一 `config/field.yaml` 的 web_v4 生成的坡道/平台 | 雷达射线 20 Hz + 轮编码器/IMU→`ProprioceptiveOdometry` | 仅 MCU 物理证据/事后误差 |
| MCU 协议测试 | 无车（状态机） | 无 | 字节帧 | 不涉及 |
| Go2 复用场地 | 复用 Nuwa 的 Go2 参考 | `nuwa_go2_field.xml`（web_v4 生成后） | 相机/雷达/IMU 适配器代码在 | 需完整 Go2 资产，本机 BLOCKED |
| meic_livo 模拟器 | meic_livo 四舵轮 | meic_livo 自己的坡道/阶梯 | 其控制器 | 自带判据 |

## 7. 验收链与最短复现

```bash
# 从仓库根目录
./scripts/sim.sh doctor
./scripts/sim.sh test
./scripts/sim.sh verify --run-id next-verify
./scripts/sim.sh audit --seeds 100
# 反例文件回放入口（同一 seed/同一输入，可重复）：
#   artifacts/P00-baseline-20261227T1252/audit.json
#   artifacts/P06-fixed-20261227T1315/audit.json
```

基线阶段的实际退出码：`tools/meic_sim_audit.py ... --seeds 100` = **1**；
`./scripts/verify_all.sh --run-id P01-verify-all` = **0**（必测 logic/physics PASS，
其余 BLOCKED，明确打印，不再“全部完成”）。

## 8. 本轮固定范围与未覆盖项

- 本机是 macOS，没有 ROS 2 Humble、完整 Go2 网格、FFmpeg/相机、GPU/TensorRT、实车串口。
  因而不把 ROS/视觉/Nav2/实车迁移写成通过。
- `artifacts/*` 是本次运行的本地证据（总大小 < 1 MB）；没有清理其他项目产物。
- 没有真实串口自动打开、没有实车指令、没有推送/远程设置修改（推送步骤记录在
  `docs/STATUS.md` 末尾；若没有凭据则保留本地 commit 与确切命令）。
