#!/usr/bin/env bash
set -eo pipefail
if [[ $# -lt 1 || $# -gt 2 ]]; then
  echo 'Usage: bash scripts/debug_br.sh TRIAL [RATE]' >&2
  exit 2
fi
root="$(cd "$(dirname "$0")/.." && pwd)"
export ROS_DOMAIN_ID="${BR_SIM_DOMAIN:-99}"
ros2 pkg prefix fast_livo >/dev/null
ros2 pkg prefix livox_ros_driver2 >/dev/null
python3 "$root/scripts/replay_br.py" "$1"
params="$(mktemp --suffix=.yaml)"
pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  rm -f "$params"
}
trap cleanup EXIT
python3 "$root/scripts/br_livo_config.py" > "$params"
"$(ros2 pkg prefix fast_livo)/lib/fast_livo/fastlivo_mapping" --ros-args --params-file "$params" &
pids+=("$!")
rviz2 -d "$root/config/br_stream.rviz" --ros-args -p use_sim_time:=true &
pids+=("$!")
sleep 2
for pid in "${pids[@]}"; do kill -0 "$pid"; done
python3 "$root/scripts/replay_br.py" "$1" --ros --rate "${2:-0.25}"
echo 'Playback finished. Close RViz to exit.'
wait "${pids[1]}"
