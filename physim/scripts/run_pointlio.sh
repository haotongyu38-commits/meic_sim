#!/usr/bin/env bash
# 用户实车雷达定位 Point-LIO 在仿真上的闭环（复用 pb2025_nvwa_ws 已编译的 point_lio）。
# 用法：physim/scripts/run_pointlio.sh
set -o pipefail
source /opt/ros/humble/setup.bash
source /data/workspace/pb2025_nvwa_ws/install/setup.bash      # point_lio + livox typesupport
source /data/workspace/nuwa_robotics/ros2/install/setup.bash # nuwa_gazebo 桥
export ROS_DOMAIN_ID=99 NUWA_HEADLESS=1 NUWA_NATIVE_LIDAR=1

cd /data/workspace/nuwa_robotics
python3 mujoco/nuwa_simulator.py > /tmp/meic_pl_sim.log 2>&1 &
SIM=$!
sleep 2
python3 /data/workspace/nuwa_robotics/ros2/install/lib/nuwa_gazebo/mujoco_ros_bridge.py \
  --ros-args -p use_cmd_vel_mux:=false > /tmp/meic_pl_bridge.log 2>&1 &
BRIDGE=$!
trap 'kill -9 $SIM $BRIDGE $PL 2>/dev/null' EXIT
sleep 6

# Point-LIO：用户实车雷达里程计（Livox MID360 非重复扫描 + IMU）
ros2 run point_lio pointlio_mapping --ros-args \
  -r livox/lidar:=/tr_robot/livox/lidar \
  -r livox/imu:=/tr_robot/imu/pointlio \
  --params-file /data/workspace/pb2025_nvwa_ws/install/point_lio/share/point_lio/config/mid360.yaml \
  > /tmp/meic_pl.log 2>&1 &
PL=$!
sleep 8

echo "===== Point-LIO 输出话题 ====="
ros2 topic list 2>/dev/null | grep -iE "cloud_registered|path|point_lio" | head

echo "===== 驱动 2 秒前进 ====="
timeout 3 ros2 topic pub -r 20 /cmd_vel/tr geometry_msgs/msg/Twist \
  "{linear: {x: 0.5}, angular: {z: 0.0}}" >/dev/null 2>&1
sleep 5

echo "===== 真值（sim_ground_truth，仅评估）====="
timeout 4 ros2 topic echo /tr_robot/sim_ground_truth --once 2>/dev/null | grep -A3 "position:"

echo "===== Point-LIO 轨迹 /path 时间戳样例 ====="
timeout 4 ros2 topic echo /path --once 2>/dev/null | grep -E "sec|nanosec" | head -8

echo "===== Point-LIO 日志尾部 ====="
tail -4 /tmp/meic_pl.log
