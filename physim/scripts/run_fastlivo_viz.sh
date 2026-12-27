#!/usr/bin/env bash
# FAST-LIVO 可视化：MuJoCo 视窗（物理场地+两台车）+ RViz2（点云/轨迹/相机）。
#
# 与 run_fastlivo_drift.sh 的区别：不设 NUWA_HEADLESS，MuJoCo 会弹出 3D 窗口；
# 并启动 RViz2 显示 FAST-LIVO 的 /Laser_map（地图）、/path（轨迹）、
# /cloud_registered（当前点云）与 /br_robot/camera/image_raw（BR 相机）。
#
# 用法：按 Ctrl+C 结束（会清理 sim/bridge/livo/rviz 子进程）。
set -o pipefail
source /opt/ros/humble/setup.bash
source /data/workspace/pb2025_nvwa_ws/install/setup.bash
source /data/workspace/nuwa_robotics/ros2/install/setup.bash
source /data/workspace/fastlivo_ws/install/setup.bash
export ROS_DOMAIN_ID=99 NUWA_NATIVE_LIDAR=1
# 不设 NUWA_HEADLESS：让 MuJoCo viewer 弹窗。

# 清理上次可能残留的进程（避免端口 8765/8766 被占导致新 sim 起不来）
pkill -9 -f "mujoco/nuwa_simulator.py" 2>/dev/null
pkill -9 -f "mujoco_ros_bridge.py" 2>/dev/null
pkill -9 -f "fastlivo_mapping" 2>/dev/null
sleep 1

cd /data/workspace/nuwa_robotics
python3 mujoco/nuwa_simulator.py > /tmp/flv_viz_sim.log 2>&1 &
SIM=$!
sleep 3
python3 /data/workspace/nuwa_robotics/ros2/install/lib/nuwa_gazebo/mujoco_ros_bridge.py \
  --ros-args -p use_cmd_vel_mux:=false > /tmp/flv_viz_bridge.log 2>&1 &
BRIDGE=$!
sleep 5
ros2 run fast_livo fastlivo_mapping \
  --ros-args \
  -r /camera/image_raw:=/br_robot/camera/image_raw \
  -r /livox/lidar:=/br_robot/livox/lidar \
  -r /livox/imu:=/br_robot/imu/data \
  --params-file /data/workspace/fastlivo_ws/src/fast_livo/config/mid_360.yaml \
  --params-file /data/workspace/fastlivo_ws/src/fast_livo/config/camera_pinhole_usr.yaml \
  > /tmp/flv_viz_livo.log 2>&1 &
LV=$!
sleep 3
rviz2 -d /data/workspace/meic_sim/config/fastlivo.rviz > /tmp/flv_viz_rviz.log 2>&1 &
RV=$!

cleanup() { kill -9 $SIM $BRIDGE $LV $RV 2>/dev/null; }
trap cleanup EXIT

echo "=============================================================="
echo " MuJoCo 视窗：物理场地 + tr/br 两台车（鼠标左键转视角、滚轮缩放）"
echo " RViz2 视窗 ：FAST-LIVO 地图/轨迹 + BR 相机"
echo " 让 FAST-LIVO 初始化 ~14s，随后自动驱动 BR 前进 8s 供观察……"
echo "=============================================================="
sleep 14
echo ">>> 驱动 BR 前进（观察 MuJoCo 车身移动 / RViz 地图生长）"
timeout 8 ros2 topic pub -r 20 /cmd_vel/br geometry_msgs/msg/Twist \
  "{linear: {x: 0.4}, angular: {z: 0.0}}" >/dev/null 2>&1
echo ">>> 自动驱动结束。现在保持运行，供你拖动视角查看。按 Ctrl+C 结束。"

# 前台等待用户 Ctrl+C
wait $SIM $BRIDGE $LV $RV 2>/dev/null
