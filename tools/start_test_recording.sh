#!/usr/bin/env bash

source /opt/ros/jazzy/setup.bash
source /home/jackson/px4_vla_ws/install/setup.bash

set -u

WORKSPACE="/home/jackson/px4_vla_ws"
RECORD_ROOT="$WORKSPACE/test_records"
STAMP="$(date '+%Y%m%d_%H%M%S')"
OUTPUT_DIR="$RECORD_ROOT/$STAMP"

mkdir -p "$OUTPUT_DIR"

echo "Test record directory:"
echo "$OUTPUT_DIR"
echo

{
  echo "timestamp=$(date --iso-8601=seconds)"
  echo "hostname=$(hostname)"
  echo "ip=$(hostname -I | xargs)"
  echo "git_commit=$(git -C "$WORKSPACE" rev-parse HEAD 2>/dev/null || echo unavailable)"
  echo "git_status_begin"
  git -C "$WORKSPACE" status --short 2>/dev/null || true
  echo "git_status_end"
  echo "agent=$(systemctl is-active px4-uxrce-agent.service 2>/dev/null || true)"
  echo "bridge=$(systemctl is-active px4-vla-bridge.service 2>/dev/null || true)"
  echo "router=$(systemctl is-active px4-mavlink-router.service 2>/dev/null || true)"
} > "$OUTPUT_DIR/session_info.txt"

"$WORKSPACE/tools/field_check.sh" \
  > "$OUTPUT_DIR/preflight.txt" 2>&1 || true

ros2 param dump /px4_vla_phase1 \
  > "$OUTPUT_DIR/bridge_parameters.yaml" 2>&1 || true

timeout 5 ros2 topic echo \
  --once /px4_vla/phase1/status \
  > "$OUTPUT_DIR/bridge_status_before_test.txt" 2>&1 || true

sudo journalctl \
  -u px4-vla-bridge.service \
  --since "10 minutes ago" \
  -o short-iso \
  --no-pager \
  > "$OUTPUT_DIR/bridge_before_test.log"

echo
echo "Initial information saved."
echo
echo "To record ROS 2 topics, run:"
echo
echo "ros2 bag record \\"
echo "  -o \"$OUTPUT_DIR/rosbag\" \\"
echo "  /px4_vla/phase1/state \\"
echo "  /px4_vla/phase1/status \\"
echo "  /fmu/out/vehicle_status_v1 \\"
echo "  /fmu/out/vehicle_local_position \\"
echo "  /fmu/out/vehicle_land_detected"
echo
echo "Press Ctrl+C in the rosbag terminal when the test ends."
