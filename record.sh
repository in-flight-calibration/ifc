#!/bin/bash

set -e

usage() {
  echo "Usage: $0 [-h|--help] [output_path]"
  echo "  output_path  Bag output directory (default: <script_dir>/records/<YYYYmmdd_HH:MM:SS>)"
}

if [ "$#" -gt 1 ]; then
  usage >&2
  exit 1
fi

case "$1" in
  -h|--help) usage; exit 0 ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUTPUT="${1:-$SCRIPT_DIR/records/$(date +%Y%m%d_%H:%M:%S)}"
mkdir -p "$(dirname "$OUTPUT")"

export RMW_IMPLEMENTATION=rmw_zenoh_cpp
source /opt/ros/$(ls /opt/ros | sort -V | tail -n 1)/setup.bash 
source "$SCRIPT_DIR/install/setup.bash"

ATOP_FILE="$OUTPUT.atop"
atop_pid=

stop_atop() {
  [ -n "$atop_pid" ] || return 0
  kill -INT "$atop_pid" 2>/dev/null || true
  wait "$atop_pid" 2>/dev/null || true
  [ -d "$OUTPUT" ] && [ -f "$ATOP_FILE" ] && mv "$ATOP_FILE" "$OUTPUT/usage.atop"
}

if command -v atop > /dev/null; then
  atop -w "$ATOP_FILE" 1 > /dev/null 2>&1 &
  atop_pid=$!
  trap stop_atop EXIT
else
  echo "atop not installed: recording without CPU/RAM usage" >&2
fi

ros2 bag record \
  -o "$OUTPUT" \
  --topics \
  /calibration_manager/calibration_results \
  /camera_estimator/camera_info \
  /camera_estimator/performance \
  /delay_estimator/flow \
  /delay_estimator/horizon \
  /delay_estimator/performance \
  /feature_tracker/features \
  /feature_tracker/performance \
  /horizon_detection/horizon \
  /horizon_detection/performance \
  /stream_telemetry/stream_info \
  /stream_telemetry/stream_telemetry \
  /telemetry_synchronizer/autopilot_telemetry \
  /terrain_model/performance \
  /terrain_model/terrain
