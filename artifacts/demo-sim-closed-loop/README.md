# sim_closed_loop 演示视频（2026-12-28）

- 文件：`sim_ramp_seed7.mp4`（1280×720，H.264，10 fps，25.3 s，约 0.56 MB）
- 封面：`poster.png`
- 录制脚本：`scripts/render_sim_video.py`
- 运行设置：`run_integrated(seed=7)`，field=web_v4，ramp.nuwa_v4.yaml，
  四舵轮模型来自用户 `女娲补天-R1-V4.zip` 的 `vehicle.js`（参数化 URDF，不是实车 CAD），
  传感器外参见 `config/sensor_extrinsics.yaml`（provisional）。
- 实际结果：DONE，x=3.96899 m，base_z=0.73498 m，估计误差 0.0123 m；
  1016 条控制记录、253 帧画面。
- 画面：MuJoCo 第三人称 + 前视 D455 RGB + 对齐深度（near→红/far→蓝/黑无效）+ HUD
  （时间/phase/x/z/speed/MCU status/ack/ready/est.error/evidence/outcome）。
- 注意：这是**坡道段** `sim_closed_loop`，不是完整 3D 导航、语义地图/OctoMap 或实车验证。
  视频为阅读性把外部视图和 D455 RGB 亮度提高了 1.25 倍（HUD 中未改变任何数据）。
- 复现（当前机器实际跑过 27 s 墙钟）：
  `.venv/bin/python scripts/render_sim_video.py --out artifacts/demo-sim-closed-loop/sim_ramp_seed7.mp4`
  `--preview-dir <dir>` 可额外保存抽样帧。需要系统 `ffmpeg`（libx264）。
- 云端说明：当前会话没有可用的云主机/凭据，所以录制是在当前 macOS 工作副本执行的；
  命令与脚本可直接在云 GPU/CPU 机器上复现（纯 Python + MuJoCo + ffmpeg，不依赖 ROS）。
