# br_policy · Python 策略镜像

你自己的 BR 上位机算法的 Python 落点。接口与前端 `Nuwa-R1/src/strategy.js` 一致：

```python
from policy import create_policy
policy = create_policy("baseline")          # baseline|greedy|random|mlp_placeholder|你的模型
policy.reset({"side": "red", "remaining_s": 25.0, "rules_profile": "match", "seed": 0})
action = policy.decide(observation)         # -> {"intent","towerId","confidence","reason"}
```

## 接入自己的模型

1. 在 `policy.py` 里继承 `BasePolicy`，实现 `reset(context)` 和 `decide(observation)`。
2. 把模型权重放到 `models/`，在 `reset()` 里加载一次。
3. 在文件底部 `POLICIES` 注册你的名字。
4. 单题验证：

```bash
echo '{"cargo":[{"object_type":"block"}],"towers":[{"id":3,"level":1,"observed_layers":[],"visible":true,"distance_m":1.2}],...}' \
  | python3 run_observation.py --policy my_policy --side red
```

## 自测

```bash
python3 test_policy.py
```

## 观测结构

见 `policy.py` 顶部注释与 `Nuwa-R1/src/perception.js`。注意：只允许使用 observation 里
的字段，禁止读取场景种子、场景文件名、隐藏物料、真值坐标、对方计划、裁判答案、未来观测。
