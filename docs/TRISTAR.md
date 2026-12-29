# BR 三星轮上阶实验机

加载 robots/br_v4_tristar.urdf，保留 models 相对路径。由 br_v4_flipper.urdf 派生，仅移除旧摆臂轮排及四个安装座。四舵轮、上装、翻腕、下探、双爪、传感器均与父模型一致。新模型没有替换默认比赛用车。

每角一根 540 mm 行程的升降导轨、一个主动轮架和三个独立驱动的小轮。轮架中心至小轮轴 193.65 mm，小轮直径 94 mm，相邻轴距 335.41 mm，对应 300 mm 踏面与 150 mm 落差的斜距。各轮架每跨一级转 120°，在相邻轮交接处降低角速度。两组前后轮架错开两个周期。真实机构的减速器、走线、导轨承载和防回驱仍需机械设计。

## 复现

在完整 meic_sim 仓库根目录执行。使用 MuJoCo 3.14.0、NumPy 和 PyYAML。视频另需 Pillow、ffmpeg、Noto Sans CJK 和 EGL。

```bash
python3 -m physim.tristar
python3 -m unittest physim.tests.test_tristar
python3 -m physim.tristar_trial > results.json
MUJOCO_GL=egl python3 scripts/tristar_film.py run.mp4
```

[八组结果](tristar_results.json) 的 peaks 依次为升降、轮架、小轮的峰值速度及峰值力或力矩。升降单位 m/s 和 N，旋转单位 rad/s 和 N·m。min_corner_N 取每角载荷最大的单轮，再取四角和全时段最小值。视频显示每角所有轮的合计，按 20 fps 抽帧。验收每 1 ms 或 0.5 ms 检查。承重阈值 5 N，每角至少一轮。全车四主轮到达目标高度、辅助轮卸载、基座速度范数低于 0.01、爬阶关节速度绝对值低于 0.05 连续 250 ms 才记为停稳。上装独立关节没有纳入停稳判据。

从静止且已对中、上装预先抬升 300 mm 开始，入口距首沿 475 mm，高台距边沿 565 mm。计时包括下放、跨越、收回和停稳。入口为三段踏面加交接平台共四次 150 mm 提升。测试使用已知场地和仿真位姿反馈控制轮速。仅初始化时设置位姿，之后由关节驱动。没有验证感知、导航、下楼、实车或整场比赛。仿真不计算内部自碰撞。轮胎摩擦、关节限值、质量和惯量均为假设。

外宽约 792 mm，1 m 通道居中单边仅余 104 mm，无法同时容纳原有 100 mm 安全带和 30 mm 定位误差。轮架全转扫掠长度约 1081 mm，收回后也需保持合适相位。不得沿用原导航包络。

[起点复测](tristar_offsets.json) 让 initial_s 在对应起点基础上增减 10、20 mm，其他配置与空载基准一致。控制器知道实际初始距离，不能等同于定位漂移测试。

[原起点试验](tristar_offsets_before.json) 在 525、535 mm 发生轮架碰沿。调整后，高台距离偏差超过 1 mm 时先用主轮缓起停对到 565 mm，额外计时 0.55 s，已测试偏差范围 ±20 mm。四组偏移高台均为 5.526 s，基准 4.976 s。入口基准 9.206 s。原速视频只有两组基准。测试不含前往台阶和自主找正耗时。

复测偏移可在 Python 中导入 physim.tristar_trial.trial，调用 trial('upper', initial_s=.585) 等。旧版失败日志来自加入主轮预对齐之前的试验。
