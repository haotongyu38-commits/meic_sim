#!/usr/bin/env bash
set -euo pipefail
if [[ $# != 1 || ! $1 =~ ^[A-Za-z][A-Za-z0-9_-]*$ ]]; then
  echo "Usage: $0 anchor_name" >&2
  exit 2
fi
exec ros2 service call /meic/calibrate_field meic_livo_msgs/srv/CalibrateField "{anchor: '$1'}"
