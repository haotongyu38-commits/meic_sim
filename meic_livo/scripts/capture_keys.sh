#!/usr/bin/env bash
set -euo pipefail
echo 'S: capture current decision sample | Q: quit'
while IFS= read -rsn 1 key; do
  case "$key" in
    s|S) ros2 service call /meic/capture_sample std_srvs/srv/Trigger '{}' || true ;;
    q|Q) exit 0 ;;
  esac
done
