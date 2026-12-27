#!/usr/bin/env bash
# 复用 nuwa_robotics 的 MuJoCo 仿真 + ROS2 桥，验证传感器流打通。
# 用法：physim/scripts/run_pipeline.sh [--check]
#   默认：启动仿真 + 桥，打印话题列表、IMU 频率、IMU/LiDAR 样例，然后退出。
set -o pipefail

source /opt/ros/humble/setup.bash
# livox 的 typesupport .so 在 pb2025_nvwa_ws（nvwa/install 里是悬空符号链接）
source /data/workspace/pb2025_nvwa_ws/install/setup.bash
# nuwa_gazebo 桥 + 配置
source /data/workspace/nuwa_robotics/ros2/install/setup.bash

export ROS_DOMAIN_ID=99
export NUWA_HEADLESS=1      # 无显示环境：跳过相机渲染（相机由 meic_sim 的引擎离屏渲染）
export NUWA_NATIVE_LIDAR=1  # 本机无 mujoco_lidar，走兼容射线扫描

cd /data/workspace/nuwa_robotics
python3 mujoco/nuwa_simulator.py > /tmp/meic_sim_sim.log 2>&1 &
SIM_PID=$!
sleep 2

# 直接运行桥脚本，PID 即真实进程（避免 ros2 run 包装进程导致 kill 不到子进程）
python3 /data/workspace/nuwa_robotics/ros2/install/lib/nuwa_gazebo/mujoco_ros_bridge.py \
  --ros-args -p use_cmd_vel_mux:=false > /tmp/meic_sim_bridge.log 2>&1 &
BRIDGE_PID=$!
trap 'kill -9 $SIM_PID $BRIDGE_PID 2>/dev/null' EXIT
sleep 12

echo "===== 话题列表 ====="
ros2 topic list 2>/dev/null | sort | grep -vE "parameter_events|rosout"

echo "===== IMU 频率 (目标约 200Hz) ====="
timeout 6 ros2 topic hz /br_robot/imu/data 2>/dev/null | head -4

echo "===== IMU 样例 ====="
timeout 5 ros2 topic echo /br_robot/imu/data --once 2>/dev/null | head -14

echo "===== LiDAR (velodyne_points) 样例 ====="
timeout 6 ros2 topic echo /tr_robot/velodyne_points --once 2>/dev/null | head -12

echo "===== 里程计 ====="
timeout 5 ros2 topic echo /tr_robot/odom --once 2>/dev/null | head -14

echo "===== 桥日志尾部 ====="
tail -4 /tmp/meic_sim_bridge.log
