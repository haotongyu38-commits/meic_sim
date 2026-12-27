#!/usr/bin/env bash
# 用户实车雷达定位 FAST-LIO2（LiDAR-Inertial）在仿真上的闭环。
# FAST-LIO2 源码在 /data/workspace/FASTLIO2_ROS2（已编译 fastlio2 包）。
# 依赖 Sophus（已装到 ~/sophus_install，CMAKE_PREFIX_PATH 见 build 脚本）。
set -o pipefail
source /opt/ros/humble/setup.bash
source /data/workspace/pb2025_nvwa_ws/install/setup.bash      # livox typesupport
source /data/workspace/nuwa_robotics/ros2/install/setup.bash # 桥
source /data/workspace/FASTLIO2_ROS2/install/setup.bash      # FAST-LIO2
export ROS_DOMAIN_ID=99 NUWA_HEADLESS=1 NUWA_NATIVE_LIDAR=1

cd /data/workspace/nuwa_robotics
python3 mujoco/nuwa_simulator.py > /tmp/meic_fl_sim.log 2>&1 &
SIM=$!
sleep 2
python3 /data/workspace/nuwa_robotics/ros2/install/lib/nuwa_gazebo/mujoco_ros_bridge.py \
  --ros-args -p use_cmd_vel_mux:=false > /tmp/meic_fl_bridge.log 2>&1 &
BRIDGE=$!
trap 'kill -9 $SIM $BRIDGE $FL 2>/dev/null' EXIT
sleep 6

# FAST-LIO2：config 经 config_path 参数加载（yaml-cpp 直接读，不是 --params-file）
ros2 run fastlio2 lio_node --ros-args \
  -r /livox/lidar:=/tr_robot/livox/lidar \
  -r /livox/imu:=/tr_robot/imu/fastlio \
  -p config_path:=/data/workspace/FASTLIO2_ROS2/fastlio2/config/lio.yaml \
  > /tmp/meic_fl.log 2>&1 &
FL=$!
sleep 8

echo "===== FAST-LIO2 输出话题 ====="
ros2 topic list 2>/dev/null | grep -iE "cloud_registered|lio_path|path" | head

echo "===== 驱动 2 秒前进 ====="
timeout 3 ros2 topic pub -r 20 /cmd_vel/tr geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}, angular: {z: 0.0}}" >/dev/null 2>&1
sleep 5

echo "===== 注册点云（估计输出）====="
timeout 5 ros2 topic echo /cloud_registered --once 2>/dev/null | grep -E "frame_id|height|width"

echo "===== 真值（仅评估）====="
timeout 4 ros2 topic echo /tr_robot/sim_ground_truth --once 2>/dev/null | sed -n '/position/,/orientation/p' | head -5

echo "===== FAST-LIO2 日志尾部 ====="
tail -4 /tmp/meic_fl.log
