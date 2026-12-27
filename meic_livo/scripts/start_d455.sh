#!/usr/bin/env bash
set -euo pipefail
if [[ $# != 1 || ! $1 =~ ^[0-9]+$ ]]; then
  echo "Usage: $0 D455_SERIAL_NUMBER" >&2
  exit 2
fi
exec ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=camera camera_name:=front serial_no:="_$1" \
  enable_color:=true enable_depth:=true align_depth.enable:=true enable_sync:=true \
  rgb_camera.color_profile:="${MEIC_RGB_PROFILE:-640x480x30}" \
  depth_module.depth_profile:="${MEIC_DEPTH_PROFILE:-640x480x30}"
