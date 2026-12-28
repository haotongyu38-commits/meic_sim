# upper_code · 上位机策略 drop-in（MuJoCo + D455 相机闭环）

把你的高层策略文件放在这里（或任意路径），实现以下任一接口即可：

```python
class Policy:
    def reset(self, context): ...       # context: side / remaining_s / rules_profile
    def decide(self, observation): ...  # -> {"intent","towerId","confidence","reason"}
```

也支持模块级 `create_policy()` 或 `decide(observation)`。`observation` 是
`meic_sim.observation.v2`，其中塔层 `observed_layers` 由 D455 RGB-D 感知得到（不是真值）。

运行：

```bash
.venv/bin/python scripts/test_camera_policy.py --file upper_code/example_policy.py
.venv/bin/python scripts/test_camera_policy.py --policy maxprofit_py   # br_policy 自动发现策略
```

流程：D455 RGB-D 感知 → 你的 `decide(obs)` → 四舵轮自主接近 → 腕部翻转 → 回拍复检 → V4 计分。
目前执行器已接 `flip` 动作；build/load/placeBall 的 MuJoCo 执行器还在继续补。
结果写到 `artifacts/camera-code-<name>/result.json`。

也可以把 Python 策略放到 `br_policy/policies/`，用 `scripts/test_upper_code.py` 在随机残局
V4 逻辑赛里与 baseline/greedy 同题对比（见 `br_policy/README.md`）。
