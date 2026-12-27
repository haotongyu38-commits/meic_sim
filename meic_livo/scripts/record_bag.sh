#!/usr/bin/env bash
set -euo pipefail
if [[ $# -lt 1 ]]; then
  echo "Usage: $0 bags/session [additional ROS topics...]" >&2
  exit 2
fi
output=$1
shift
mkdir -p "$(dirname "$output")"
exec ros2 bag record -o "$output" \
  /livox/lidar /livox/imu "${MEIC_CLOUD_TOPIC:-/cloud_registered}" /tf /tf_static \
  /camera/front/color/image_raw /camera/front/color/camera_info \
  /camera/front/aligned_depth_to_color/image_raw /camera/front/depth/image_rect_raw \
  /meic/route/path /meic/route/staging /meic/route/status /meic/route_cmd_vel \
  /meic/ramp/status /meic/robot_state /meic/control /meic/alignment /meic/decision "$@"
