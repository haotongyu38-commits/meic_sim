# 建图后采集与训练

## 给建图节点接入 FAST-LIVO2 或已有雷达定位

**先用你车上已经稳定的雷达里程计。** 只要它能输出逐帧去畸变雷达点，以及采集时刻的车体位姿，相机上色和数据采集就能工作。在此配置里，D455 提供语义外观和局部深度核验，里程计可以使用 MID360 和 IMU。俯视图不依赖 B132 的绿色框。

- 对沿用官方 [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2) 的 ROS 1 方案，常规 `/cloud_registered` 在 LIVO 模式下受参与融合的相机视野过滤，并且官方发布处默认填发布时刻。仓库的可选脚本给兼容的 ROS 1 源码添加 `/meic/cloud_unfiltered`，以 LIO 观测时间发布其中的全视野点云，并让同次发布的里程计和 TF 使用该时间。脚本输出 diff，由你在 FAST-LIVO2 的独立工作树应用和重编译：

  ```bash
  python3 scripts/fast_livo2_cloud_patch.py /path/to/FAST-LIVO2 > /tmp/meic_fast_livo2.patch
  git -C /path/to/FAST-LIVO2 apply --check /tmp/meic_fast_livo2.patch
  git -C /path/to/FAST-LIVO2 apply /tmp/meic_fast_livo2.patch
  ```

  ROS 1 上游和本仓库有 ROS 版本边界。使用已有的 ROS 1 到 ROS 2 桥传这个标准 PointCloud2 和动态 TF。启用 LIVO 时还要让上游收到主相机 RGB，完成自己的相机模型、外参和同步设置。实车 Humble 上已有原生 ROS 2 移植时可直接配置它的未裁剪注册点云和 TF，按相同时间契约接入。
- 将 `mapper.cloud_topic` 改成实际 ROS 2 话题。如果输出世界帧为 `camera_init`，用经过标定的 `map → camera_init` 把里程计对齐到赛场。按上游实际里程计子帧（官方示例为 `aft_mapped`）设置与 `base_link` 的刚体关系。同一个 TF 子帧只由一套来源发布。
- D455 固定在车体后，实测出 `base_link → D455 的安装帧`，通过 URDF 或静态 TF 发布，驱动内部安装帧到光学帧的变换由驱动发布。使用 RGB 内参和光学帧方向。如果相机外参是直接相对于 MID360 标定的，把两组关系合成到同一 TF 树。
- 地面为 Z=0 后按目标实测尺寸和高度调整 `z_edges`。默认是地面附近和约 350 mm 级方块分层的起步值。对局期间改网格、场地图尺寸或目标列表后，重新生成样本并训练对应模型。

如采用比赛起点的人工摆车标记，使用 [README 的手动锁定场地 TF](../README.md#手动锁定场地-tf)。启动录包前先检查 `map → base_link`。

## 现场验收

```bash
ros2 topic hz /cloud_registered                     # 换成实际话题
ros2 topic hz /camera/front/color/image_raw
ros2 topic hz /camera/front/aligned_depth_to_color/image_raw
ros2 run tf2_ros tf2_echo map base_link
ros2 run rqt_image_view rqt_image_view
```

可用 `debug.launch.py` 同时打开 RViz 与调试窗口，或者单独在 rqt 中看 `/meic/front_projection`。让塔静止，BR 横移再转弯，青色雷达投影应贴着图像上的实际塔面，橙色表示被当前筛选条件拒绝的投影。再看 `/meic/bev_preview`，同一座塔应落在相同场地网格。投影在静止时就偏，一般先查内外参、光学坐标和帧名。只有行驶时偏，优先查相机与雷达采集时间、TF 插值和点云去畸变。测得固定时间偏移后可设 `mapper.ros__parameters.rgb_time_offset_s`。该值加到相机驱动时间戳上，同时用于对齐深度。比如确认驱动标记比雷达时间基准晚 20 ms，填 `-0.020`。默认是零。`rgb_slop_s` 控制点云前后均可选的最大时间差，`rgb_pair_wait_s` 允许短暂等待下一张 RGB。相机 TF 暂缺时，几何会先进图，上色在 `cloud_tf_wait_s` 内重试。默认配对阈值、统计字段和实车验收见 [传感器时序与比赛地形](TIMING_TERRAIN.md)。

把一块移走再回到同一位置观察。能看到原位置后方的有效深度时，旧点可以被清理。遮挡或退到视野外时，颜色和几何逐步过期。俯视图可以保留看到的侧面高度信息，覆盖仍受一台相机的视野和雷达回波限制。

## 录一局并保存决策样本

1. 新的一局建一个新目录，比如 `datasets/match_01`，和 bag 名字一一对应。采集时保持在 `execute:=false`。
2. 另开一个终端在开局之前录包。若地图输入用补丁话题，设 `MEIC_CLOUD_TOPIC=/meic/cloud_unfiltered`。底层驱动用其它话题名时，把它们加在命令的输出路径后。

   ```bash
   bash scripts/record_bag.sh bags/match_01
   ```
3. 有 MCU 时启动 `serial:=true` 来记录它的真实状态。没有 MCU 时另开终端运行手动状态脚本，操作手实际夹取、放置后更新状态。每条记录持矿位要和实车或演示场景同步：

   ```bash
   python3 scripts/dataset_state.py
   # 连续运行的节点接受参数修改
   ros2 param set /dataset_state holding true
   ros2 param set /dataset_state remaining_s 90
   ros2 param set /dataset_state holding false
   ```
4. 使用调试 launch 时，直接在窗口按 S 或点击 Capture。也可启动 `bash scripts/capture_keys.sh` 在终端按 S。交接完成、准备选塔、计划复核或塔况变化时保存样本。采集接口只保存点云、位姿和 BR 状态仍然新鲜的快照。若提示 `No recent robot_state`，查看状态是否有发布及时间戳是否和传感器一致。
5. 每次采集得到 `.npz` 和 `.png`。NPZ 含 `[高度层, 行, 列, 通道]` 的 uint8 张量与 JSON 元数据。格子按 `x→列, y→行`，预览会翻转行使 +Y 向上。通道依次为 R/G/B、几何有效位、颜色有效位、几何新鲜度、颜色新鲜度。元数据有 BR 的位置、朝向、持矿、时间和下位机状态。黑色像素可以是真黑色或无颜色证据，模型通过有效位区分。
6. 离线查看样本和允许动作，标注实际应该采取的动作。只看这个时间点的地图和 BR 状态，不用后来看到的塔况。把塔变化、矿被移走、视觉漏检和等待复核都纳入样本。

   ```bash
   sample="$(find datasets/match_01 -name '*.npz' | sort | head -n 1)"
   ros2 run meic_livo dataset inspect "$sample"
   # 以下标签取决于样本中的真实情况
   ros2 run meic_livo dataset label "$sample" inspect:tower_a
   # 要更正已写标签，加 --replace
   ```

可选回放：先关闭实时传感器与真实串口，再用同一配置启动 `bringup.launch.py use_sim_time:=true`，将 `dataset_dir` 指向新目录，再用 `ros2 bag play bags/match_01 --clock --rate 0.5` 从开局播放。按需在决策时刻按 S。回放用已录制的注册点云和 TF，避免同时重跑里程计发布重复数据。原始传感器也留在 bag 里，未来需要比较两种里程计时可重新从原始数据生成注册点云。估计末尾、暂停太久或传感器数据缺失时跳过没有足够观测的片段。

## 训练与实车验证

按整局分训练和验证。单局的高相似连续帧只能进同一边。给每个准备部署的动作分别收集覆盖多个对局的样本。

```bash
ros2 run meic_livo dataset train --field field.local.yaml \
  --train datasets/match_01 datasets/match_02 \
  --val datasets/match_03 --out models/br_v1.npz
```

脚本用空间池化后的分层俯视图、位姿、持矿、剩余时间和 MCU 状态训练 MLP。训练没有见过的动作不会参与部署选择。输出绑定场地配置和网格版本。先在下一局用 `model:=绝对路径` 开启预览，查看 `/meic/decision`，比较选错塔、因旧观察白跑和漏检后恢复三件事。最后根据同局运行结果决定是否接入真实执行。
