# 女娲补天 BR 仿真平台（meic_sim）

在保留 Nuwa-R1 原比赛场地与可视化界面的前提下，为「自己的 BR 自主决策算法」加装了：
随机残局出题、比赛状态保存/恢复、同一残局多算法对比、批量评测与统计、一个可替换的
算法接口，以及一套 **MuJoCo 物理仿真闭环**（四舵轮底盘 + 虚拟 MCU 串口 + 相机/雷达/IMU
+ 视觉/雷达定位/导航/决策算法回灌）。

- 逻辑层：`Nuwa-R1/`（残局/策略/基准）
- 物理层：`physim/`（四舵轮、MEIC v2 串口、全场地、闭环）
- BR 上位机：`meic_livo/`（四舵轮控制、坡道/阶梯/路线 2.5D 导航、决策、协议）
- 视觉：`vision/`（R9 三模型）；定位：`localization/`（KISS-ICP / Point-LIO / FAST-LIVO）
- 仿真器/桥/FAST-LIVO 配置：`nuwa_robotics/`、`fastlivo/`

**复现依赖见 `docs/DEPENDENCIES.md`**，使用与测试见 `docs/测试与使用指南.md`。

---

## 一、最快上手

```bash
cd meic_sim
./scripts/sim.sh doctor      # 检查环境（需 Node 22+，本机优先用 ~/.nvm/versions/node/v22.23.4）
./scripts/sim.sh build       # 安装依赖并构建（首次）
./scripts/sim.sh run         # 打开浏览器可视化（http://127.0.0.1:5173/）
```

打开页面后：

- 右上角 **「残局」** 按钮（或按 **N**）打开工具箱。
- 「随机生成」按给定种子出一题 BR 决策残局，剩余 25 秒，直接载入赛场。
- 在工具箱「换算法重赛」里选择算法 A / B，点「本局 A/B 对比」或「批量评测并统计」。
- 「手动编辑状态」可以改 BR 位姿、持物、塔层序、球状态和剩余时间（改的是仿真真值）。

不想开浏览器，也能命令行跑：

```bash
./scripts/sim.sh test                              # 全部自动测试
./scripts/sim.sh endgame --seed 42 --remaining 25 --side red --difficulty hard
./scripts/sim.sh benchmark --seeds 10 --algo baseline --algo2 greedy
./scripts/sim.sh fork --case <cases/某局目录> --lock br,cargo,time --count 8
./scripts/sim.sh retry --case <cases/某局目录> --algo baseline
```

---

## 二、目录结构

```
meic_sim/
├── Nuwa-R1/                    # 原比赛场地 + 可视化（上游，保留原模式）
│   ├── src/match.js            # 规则引擎（新增 BR 算法接管钩子，原模式不受影响）
│   ├── src/snapshot.js         # 状态序列化/恢复 + 守恒校验
│   ├── src/endgame.js          # 随机残局生成器、分叉变体、模板、手动编辑原语
│   ├── src/perception.js       # 合成观测适配器 + 输入白名单 + 哈希
│   ├── src/strategy.js         # BR 决策算法接口 + 内置基线
│   ├── src/benchmark.js        # 同题多算法对比 + 批量统计
│   ├── src/endgame-ui.js       # 残局工具箱 GUI
│   └── cli/sim.mjs             # 逻辑版命令行入口
├── br_policy/                  # Python 策略镜像（你的模型落点）
│   ├── policy.py               # reset(context)/decide(observation) 接口 + 基线
│   ├── run_observation.py      # 观测 → 决策 的适配器
│   └── test_policy.py          # Python 策略自测
├── scripts/sim.sh              # 一键脚本
├── cases/                      # 保存的残局（scenario.json / result.json）
└── docs/STATUS.md              # 阶段记录、证据、缺陷与下一步
```

---

## 三、你要改哪里（接入自己的 BR 算法）

### 方案 A：直接在网页里跑（JS，最快）

在 `Nuwa-R1/src/strategy.js` 里加一个工厂函数，实现同样的 `reset(context)` / `decide(observation)`：

```js
export function createMyPolicy(seed) {
  let side = 'red'
  return {
    name: 'my_policy',
    reset(ctx = {}) { side = ctx.side || 'red' },
    decide(obs) {
      // 只读 obs 里能拿到的字段（见第四节），返回高层动作：
      return { intent: 'build', towerId: 0, confidence: 0.8, reason: '...' }
    }
  }
}
```

然后注册到文件底部的 `STRATEGIES`：

```js
export const STRATEGIES = { ..., my_policy: createMyPolicy }
```

重新 `./scripts/sim.sh build`，工具箱里就会出现 `my_policy`。

### 方案 B：Python 模型（推荐，方便移植训练模型）

在 `br_policy/policy.py` 里写一个 `BasePolicy` 子类，`decide(observation)` 返回同样的
动作 dict；在 `POLICIES` 里注册。用 `run_observation.py` 单题验证：

```bash
cd br_policy
echo '{"cargo":[],"towers":[...],"transfer_pad":{...},...}' | python3 run_observation.py --policy my_policy --side red
```

模型权重放在 `br_policy/models/`，在 `reset()` 里加载一次。

### 动作契约（高层意图，不输出轮速）

```text
{ intent: 'wait' | 'load' | 'build' | 'placeBall' | 'flip' | 'stop',
  towerId?: number, confidence: 0..1, reason: string }
```

低层（路线、对准、能力校验、故障停车）仍由引擎负责；`build` 的 `towerId` 是观测里
塔的 `id`（静态场地编号），引擎会校验物料/层序/可达性。

---

## 四、观测与真值严格分离

- **真值**（`match` 对象：塔的 `parts`、球精确位置、对方计划、比分明细、场景种子）
  只交给场景生成器、裁判和离线评测器，**绝不**直接进 `decide()`。
- **观测**（`perception.js` 的输出）只含 BR 当时能得到的：本车位姿与置信度、持物与
  机构反馈、剩余时间、可见塔的几何/颜色/证据年龄、交接区可见库存、球状态、对手可见
  位置、静态场地资料、观测历史。

观测顶层键白名单见 `perception.js` 的 `INPUT_WHITELIST`，测试会核对「不泄漏字段」。
合成观测已明确标注，**不据此报告真实感知性能**。

---

## 五、命令行

```bash
./scripts/sim.sh <doctor|build|run|test|endgame|retry|fork|benchmark>
```

- `endgame --seed 42 --remaining 25 --side red --difficulty hard [--template t03] [--count 1]`
- `retry --case <目录|scenario.json> --algo baseline --side red`
- `fork --case <目录> --lock br,cargo,time --count 8 --side red`
- `benchmark --seeds 10 --algo baseline --algo2 greedy [--case <目录>] [--remaining 25]`

`benchmark` 输出每局首动作、分差、胜平负、均值分差与 95% 置信区间、违规数；每局原始
结果写入 `cases/<episode>/result.json`。

---

## 六、快捷键（与原有不冲突）

| 键 | 动作 |
| --- | --- |
| N | 打开残局工具箱 |
| Shift+N | 基于当前局分叉 8 个变体 |
| Shift+R | 原局重赛（R 仍是申请重试） |
| B | 打开残局工具箱（批量入口） |

原有 W/A/S/D/Q/E/F/T/V/C/R/H/M/P/1–4/空格/回车 全部保留。

---

## 七、测试与验收证据

```bash
./scripts/sim.sh test          # 27 个 JS 引擎/逻辑测试 + 5 个 Python 策略测试
node tests/gui_smoke.mjs       # 需本机 google-chrome：无头加载 GUI、点开工具箱、随机出题
```

已实测的验收点（见 `docs/STATUS.md`）：

- 100 个种子全部生成合法局面，物料守恒（块 + 塔顶）通过。
- 模板 t01–t06 覆盖；t07–t12 登记为「未实现 → 降级通用残局」。
- 「相同可见信息、不同隐藏塔况」对：观测哈希一致，隐藏真值不同。
- 序列化/恢复往返一致；同一种子确定复现。
- A/B 对比产出配对分差、胜平负、置信区间。

---

## 八、已知边界与下一步

- 逻辑版没有物理接触、真实传感器、串口。BR 的「到达」「夹取」「放置」沿用原引擎的
  定时任务与计分，**不是**物理闭环。
- 后续按 `MEIC_SIM_PROMPTS.md` 顺序接入：实车 URDF（P03）、物理引擎与虚拟传感器
  （P02/P04）、雷达导航（P07）、视觉识别（P06）、机构控制（P08）、虚拟串口（P03）。
- 真实串口、实车、远端仓库一律不碰。
