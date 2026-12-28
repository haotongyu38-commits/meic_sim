# maxprofit 收益型决策树（camera-derived observation + 随机残局）

- 实现：`Nuwa-R1/src/strategy.js` → `createMaxProfit`（注册名 `maxprofit`），只吃
  `perception.buildObservation()` 的 visible / remembered / unknown 字段，不读 match 真值、种子、未来帧。
- 设计参照 `meic_livo/ros/meic_livo/meic_livo/{policy.py,autonomy.py}`：
  evidence gating（`visible/remembered/unknown`、`evidence_age_s`）、`wait` 中止条件，
  以及 `routes.py` 的 fallback/一致性原则；动作价值 = 即时分 + 成塔/保护法则/五色石预期收益 − 距离/时间/旧证据惩罚。
- 覆盖：持球/持块/持帽/空载；可见/记忆/未知塔；补塔基/中段/塔顶；翻塔；交接区装料；
  保护法则（2 满塔 + 公共/L2）；剩余时间不足停车；无已知合法目标不盲猜。
- 单测：`Nuwa-R1/tests/maxprofit_decision.test.mjs` 6 组（各高层 intent、记忆/未知、保护法则、无目标、随机残局评测）。
- 随机残局 70 个（剩余 10/15/20/25/30/40/60s；红蓝双方；normal/hard）：
  * baseline mean Δ = -18.50，mean final = 598.43
  * greedy   mean Δ = -2.79，mean final = 614.14
  * **maxprofit mean Δ = +40.50，mean final = 657.43**（wins 37 / losses 31）
  * paired vs baseline: +59.0 分，33 胜 / 9 负 / 28 平
  * paired vs greedy: +43.3 分，29 胜 / 10 负 / 31 平
  * 0.06 观测噪声 30 例：maxprofit -5.17，baseline -18.67，greedy -12.50（仍最优）
- 仍需：把这棵决策树接进 MuJoCo 闭环 / 实际 D455 感知，并做抓取-释放-堆塔-翻转-计分动力学；未冒充已接实车。
- 命令：`cd Nuwa-R1 && node --test tests/maxprofit_decision.test.mjs`；`node scripts/eval_maxprofit.mjs`。
