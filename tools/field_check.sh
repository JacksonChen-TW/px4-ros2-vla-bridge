#!/usr/bin/env bash

source /opt/ros/jazzy/setup.bash
source /home/jackson/px4_vla_ws/install/setup.bash

echo
echo "========== SYSTEM =========="
echo "Host: $(hostname)"
echo "IP: $(hostname -I)"
echo "Uptime: $(uptime -p)"

echo
echo "========== SERVICES =========="
printf "Agent : "
systemctl is-active px4-uxrce-agent.service || true

printf "Bridge: "
systemctl is-active px4-vla-bridge.service || true

echo
echo "========== BRIDGE =========="
timeout 5 ros2 topic echo --once /px4_vla/phase1/state \
  2>/dev/null || echo "Bridge state unavailable"

echo
echo "========== VEHICLE STATUS =========="
timeout 5 ros2 topic echo --once /fmu/out/vehicle_status_v1 \
  2>/dev/null | \
grep -E 'arming_state:|nav_state:|failsafe:|gcs_connection_lost:|pre_flight_checks_pass:' \
|| echo "VehicleStatus unavailable"

echo
echo "========== LOCAL POSITION =========="
timeout 5 ros2 topic echo --once /fmu/out/vehicle_local_position \
  2>/dev/null | \
grep -E 'xy_valid:|z_valid:|v_xy_valid:|v_z_valid:|heading_good_for_control:|xy_global:|z_global:|dead_reckoning:' \
|| echo "LocalPosition unavailable"

echo
echo "========== SAFETY =========="
ros2 param get /px4_vla_phase1 auto_start 2>/dev/null \
  || echo "auto_start unavailable"

echo
echo "========== POWER =========="
vcgencmd get_throttled 2>/dev/null || true
vcgencmd measure_temp 2>/dev/null || true

echo
echo "============================="
