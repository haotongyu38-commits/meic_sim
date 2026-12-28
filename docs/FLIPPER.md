# BR 摆臂轮排实验版

从 robots/br_v4_flipper.urdf 打开。保留旧机型供对照。参考 [NuBot Rescue](https://github.com/nubot-nudt/NuBot_Rescue_Gazebo) 和 [Search and Rescue Robot](https://github.com/nikhil-prasad-k/Search-and-Rescue-Robot) 的履带底盘和摆臂布局。这里只采用前后摆臂思路，使用分立驱动滚轮，没有复制履带插件。滚轮之间有空隙，不能等同履带牵引。

每侧一套整体下放轮排，中间五轮，前后各四轮。左右独立下放，前后共四个摆臂。在试验中轮排只下放一次，前臂保持预设角度，未实现载荷闭环。两侧共 26 个轮轴独立驱动是假设，未建皮带、链轮或减速器。平展外长约 1322 mm，宽约 726 mm，未验证比赛尺寸。尚未集成导航。上装与摆臂自碰撞、安装干涉、驱动选型与惯量仍需校核。

原始 models/nuwa_r1_v4/vehicle.js 的 moveLift 包含前伸后下探。原 URDF 的两爪是 20 mm 厚的居中方盒，开口 180 至 330 mm。现在改用 models/web_vehicles/red_BR 已拆分的底座、升降、伸缩、夹爪 OBJ，避免底座残留静态夹爪。保留 lift_joint、reach_joint、jaw_left_joint、jaw_right_joint、wrist_joint，新增 drop_joint。对称开口为 180 mm 加左右行程之和，每侧 0 至 104 mm。200、210、350 mm 对应单侧 10、15、85 mm。翻腕改用两侧夹持轴 Y，正转方向有变。下探沿负 Z，最大 155 mm。控制器应按原逻辑只在前伸充分时下探，URDF 本身未设置联锁。原网页可变长度构件用刚体近似。运动学测试只验证轴位和指间距，不代表能夹住物品。

从仓库根目录运行

```bash
python3 -m physim.flipper
python3 -m unittest physim.tests.test_flipper
python3 -m physim.flipper_trial
MUJOCO_GL=egl python3 scripts/flipper_film.py preview.mp4
```

[实测失败日志](flipper_trial.json) 保留首次少于四个承重轮、碰撞、超姿态或超时的停止原因。入口 3.250 s 和高台 2.172 s 均只余两轮超过 5 N。这是中止时刻。不能用于比赛计时。固定角度试验没有通过，下一步需要验证摆臂角和轮排载荷联动。录像仅为关节运动学检查。
