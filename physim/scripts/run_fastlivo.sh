#!/usr/bin/env bash
set -o pipefail
source /opt/ros/humble/setup.bash
source /data/workspace/pb2025_nvwa_ws/install/setup.bash
source /data/workspace/nuwa_robotics/ros2/install/setup.bash
source /data/workspace/fastlivo_ws/install/setup.bash
export ROS_DOMAIN_ID=99 NUWA_HEADLESS=1 NUWA_NATIVE_LIDAR=1
cd /data/workspace/nuwa_robotics
python3 mujoco/nuwa_simulator.py > /tmp/lv_sim.log 2>&1 &
SIM=$!
sleep 2
python3 /data/workspace/nuwa_robotics/ros2/install/lib/nuwa_gazebo/mujoco_ros_bridge.py --ros-args -p use_cmd_vel_mux:=false > /tmp/lv_bridge.log 2>&1 &
BRIDGE=$!
trap 'kill -9 $SIM $BRIDGE $LV 2>/dev/null' EXIT
sleep 6
# FAST-LIVO（LiDAR-惯性-视觉融合）
ros2 run fast_livo fastlivo_mapping \
  --ros-args \
  -r /camera/image_raw:=/br_robot/camera/image_raw \
  -r /livox/lidar:=/br_robot/livox/lidar \
  -r /livox/imu:=/br_robot/imu/data \
  --params-file /data/workspace/fastlivo_ws/src/fast_livo/config/mid_360.yaml \
  --params-file /data/workspace/fastlivo_ws/src/fast_livo/config/camera_pinhole_usr.yaml \
  > /tmp/lv.log 2>&1 &
LV=$!
sleep 10
echo "===== FAST-LIVO 输出话题 ====="
ros2 topic list 2>/dev/null | grep -iE "cloud_registered|odometry|path|body" | head
echo "===== 日志 ====="
tail -15 /tmp/lv.log
