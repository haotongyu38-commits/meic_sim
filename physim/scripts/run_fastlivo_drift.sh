#!/usr/bin/env bash
# FAST-LIVO（相机-雷达-惯性融合）漂移量化端到端脚本。
#
# 三传感器都在 BR 车上，雷达用原生 MID360（NUWA_NATIVE_LIDAR=1）。
# 输出：真值位移 vs FAST-LIVO /path 位移 与 漂移%。
#
# 关键前置（一次）：
#   1) bridge 的 install 副本必须与源码一致（BR livox/velodyne 发布、yaw 夹紧）：
#        cp nuwa_robotics/ros2/nuwa_gazebo/scripts/mujoco_ros_bridge.py \
#           nuwa_robotics/ros2/install/lib/nuwa_gazebo/mujoco_ros_bridge.py
#   2) fast_livo/config/camera_pinhole_usr.yaml = 480x360 / fovy=52（fx=369.05）
#   3) fast_livo/config/mid_360.yaml extrin_calib = BR 的 IMU/LiDAR/Camera 外参
set -o pipefail
source /opt/ros/humble/setup.bash
source /data/workspace/pb2025_nvwa_ws/install/setup.bash
source /data/workspace/nuwa_robotics/ros2/install/setup.bash
source /data/workspace/fastlivo_ws/install/setup.bash
export ROS_DOMAIN_ID=99 NUWA_HEADLESS=1 NUWA_NATIVE_LIDAR=1

cd /data/workspace/nuwa_robotics
python3 mujoco/nuwa_simulator.py > /tmp/flv_sim.log 2>&1 &
SIM=$!
sleep 2
python3 /data/workspace/nuwa_robotics/ros2/install/lib/nuwa_gazebo/mujoco_ros_bridge.py \
  --ros-args -p use_cmd_vel_mux:=false > /tmp/flv_bridge.log 2>&1 &
BRIDGE=$!
sleep 5
ros2 run fast_livo fastlivo_mapping \
  --ros-args \
  -r /camera/image_raw:=/br_robot/camera/image_raw \
  -r /livox/lidar:=/br_robot/livox/lidar \
  -r /livox/imu:=/br_robot/imu/data \
  --params-file /data/workspace/fastlivo_ws/src/fast_livo/config/mid_360.yaml \
  --params-file /data/workspace/fastlivo_ws/src/fast_livo/config/camera_pinhole_usr.yaml \
  > /tmp/flv_livo.log 2>&1 &
LV=$!
trap 'kill -9 $SIM $BRIDGE $LV 2>/dev/null' EXIT
sleep 14   # 让 FAST-LIVO 完成 IMU 初始化与首个 LIO/VIO 帧

python3 /data/workspace/meic_sim/localization/measure_drift.py

echo "===== FAST-LIVO 三传感器接收计数（应三路都非零）====="
grep -oE "get point cloud|get imu|Get image" /tmp/flv_livo.log | sort | uniq -c
echo "===== 日志尾 ====="
tail -6 /tmp/flv_livo.log
