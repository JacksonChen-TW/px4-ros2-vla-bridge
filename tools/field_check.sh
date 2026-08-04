#!/usr/bin/env bash

source /opt/ros/jazzy/setup.bash
source /home/jackson/px4_vla_ws/install/setup.bash

set -u

REASONS=()
WARNINGS=()

add_reason() {
  REASONS+=("$1")
}

add_warning() {
  WARNINGS+=("$1")
}

get_topic_once() {
  local topic="$1"
  timeout 5 ros2 topic echo --once "$topic" 2>/dev/null
}

get_value() {
  local content="$1"
  local key="$2"

  awk -F': ' -v wanted="$key" '
    $1 == wanted {
      print $2
      exit
    }
  ' <<< "$content"
}

service_state() {
  systemctl is-active "$1" 2>/dev/null || true
}

echo
echo "=================================================="
echo "          PX4 VLA FIELD / PREFLIGHT CHECK"
echo "=================================================="

echo
echo "========== SYSTEM =========="
echo "Host       : $(hostname)"
echo "IP         : $(hostname -I | xargs)"
echo "Uptime     : $(uptime -p)"
echo "Git commit : $(git -C /home/jackson/px4_vla_ws log -1 --oneline 2>/dev/null || echo unavailable)"

GIT_STATUS="$(git -C /home/jackson/px4_vla_ws status --short 2>/dev/null || true)"

if [[ -n "$GIT_STATUS" ]]; then
  add_warning "Git working tree contains uncommitted changes."
fi

echo
echo "========== SERVICES =========="

AGENT_STATE="$(service_state px4-uxrce-agent.service)"
BRIDGE_SERVICE_STATE="$(service_state px4-vla-bridge.service)"
ROUTER_STATE="$(service_state px4-mavlink-router.service)"

printf "Agent  : %s\n" "$AGENT_STATE"
printf "Bridge : %s\n" "$BRIDGE_SERVICE_STATE"
printf "Router : %s\n" "$ROUTER_STATE"

[[ "$AGENT_STATE" == "active" ]] ||
  add_reason "PX4 Micro XRCE-DDS Agent is not active."

[[ "$BRIDGE_SERVICE_STATE" == "active" ]] ||
  add_reason "PX4 VLA Bridge service is not active."

[[ "$ROUTER_STATE" == "active" ]] ||
  add_reason "MAVLink Router service is not active."

echo
echo "========== SERIAL OWNERSHIP =========="

AMA_OWNER="$(
  lsof -t /dev/ttyAMA0 2>/dev/null |
  head -n1 |
  xargs -r ps -o comm= -p 2>/dev/null |
  xargs
)"

ACM_OWNER="$(
  lsof -t /dev/ttyACM0 2>/dev/null |
  head -n1 |
  xargs -r ps -o comm= -p 2>/dev/null |
  xargs
)"

printf "/dev/ttyAMA0 : %s\n" "${AMA_OWNER:-unclaimed}"
printf "/dev/ttyACM0 : %s\n" "${ACM_OWNER:-unclaimed}"

if [[ "$AMA_OWNER" != MicroXRCE* ]]; then
  add_reason "/dev/ttyAMA0 is not owned by MicroXRCEAgent."
fi

if [[ "$ACM_OWNER" != mavlink-r* ]]; then
  add_reason "/dev/ttyACM0 is not owned by mavlink-routerd."
fi

echo
echo "========== BRIDGE =========="

BRIDGE_TOPIC="$(
  get_topic_once /px4_vla/phase1/state || true
)"

BRIDGE_STATE="$(
  get_value "$BRIDGE_TOPIC" "data"
)"

printf "State      : %s\n" "${BRIDGE_STATE:-unavailable}"

if [[ -z "$BRIDGE_STATE" ]]; then
  add_reason "Bridge state topic is unavailable."
elif [[ "$BRIDGE_STATE" != "READY" ]]; then
  add_reason "Bridge state is ${BRIDGE_STATE}, not READY."
fi

AUTO_START="$(
  ros2 param get /px4_vla_phase1 auto_start 2>/dev/null |
  awk '{print $NF}'
)"

printf "Auto start : %s\n" "${AUTO_START:-unavailable}"

if [[ "$AUTO_START" != "False" && "$AUTO_START" != "false" ]]; then
  add_reason "Bridge auto_start is not disabled."
fi

get_ros_param() {
  local parameter="$1"

  ros2 param get /px4_vla_phase1 "$parameter" 2>/dev/null |
  sed -E 's/^[A-Za-z_]+ value is: //'
}

TAKEOFF_HEIGHT="$(get_ros_param takeoff_height_m)"
INITIAL_HOVER="$(get_ros_param initial_hover_sec)"
MOVE_FORWARD="$(get_ros_param move_forward_m)"
MOVE_TIMEOUT="$(get_ros_param move_timeout_sec)"
HORIZONTAL_TOLERANCE="$(get_ros_param horizontal_tolerance_m)"
VERTICAL_TOLERANCE="$(get_ros_param move_vertical_tolerance_m)"
HORIZONTAL_SPEED_TOLERANCE="$(get_ros_param horizontal_speed_tolerance_mps)"
MOVE_STABLE_TIME="$(get_ros_param move_stable_time_sec)"
WAYPOINT_HOVER="$(get_ros_param hover_at_point_sec)"
MAX_HORIZONTAL_DISTANCE="$(get_ros_param max_horizontal_distance_m)"

echo
echo "========== MISSION CONFIGURATION =========="

printf "Takeoff height        : %s m\n" "${TAKEOFF_HEIGHT:-unavailable}"
printf "Initial hover         : %s s\n" "${INITIAL_HOVER:-unavailable}"
printf "Forward distance      : %s m\n" "${MOVE_FORWARD:-unavailable}"
printf "Move timeout          : %s s\n" "${MOVE_TIMEOUT:-unavailable}"
printf "Horizontal tolerance  : %s m\n" "${HORIZONTAL_TOLERANCE:-unavailable}"
printf "Vertical tolerance    : %s m\n" "${VERTICAL_TOLERANCE:-unavailable}"
printf "Horizontal speed tol. : %s m/s\n" "${HORIZONTAL_SPEED_TOLERANCE:-unavailable}"
printf "Arrival stable time   : %s s\n" "${MOVE_STABLE_TIME:-unavailable}"
printf "Waypoint hover        : %s s\n" "${WAYPOINT_HOVER:-unavailable}"
printf "Maximum distance      : %s m\n" "${MAX_HORIZONTAL_DISTANCE:-unavailable}"

for entry in \
  "takeoff_height_m:$TAKEOFF_HEIGHT" \
  "initial_hover_sec:$INITIAL_HOVER" \
  "move_forward_m:$MOVE_FORWARD" \
  "move_timeout_sec:$MOVE_TIMEOUT" \
  "horizontal_tolerance_m:$HORIZONTAL_TOLERANCE" \
  "move_vertical_tolerance_m:$VERTICAL_TOLERANCE" \
  "horizontal_speed_tolerance_mps:$HORIZONTAL_SPEED_TOLERANCE" \
  "move_stable_time_sec:$MOVE_STABLE_TIME" \
  "hover_at_point_sec:$WAYPOINT_HOVER" \
  "max_horizontal_distance_m:$MAX_HORIZONTAL_DISTANCE"
do
  name="${entry%%:*}"
  number="${entry#*:}"

  if ! awk -v value="$number" \
    'BEGIN {
      exit !(
        value ~ /^[0-9]+([.][0-9]+)?$/ &&
        value > 0
      )
    }'
  then
    add_reason "Mission parameter ${name} is unavailable or not positive."
  fi
done

if awk \
  -v move="$MOVE_FORWARD" \
  -v maximum="$MAX_HORIZONTAL_DISTANCE" \
  'BEGIN { exit !(move > maximum) }'
then
  add_reason "Forward distance exceeds the configured maximum distance."
fi

echo
echo "========== VEHICLE STATUS =========="

VEHICLE_STATUS="$(
  get_topic_once /fmu/out/vehicle_status_v1 || true
)"

ARMING_STATE="$(get_value "$VEHICLE_STATUS" "arming_state")"
NAV_STATE="$(get_value "$VEHICLE_STATUS" "nav_state")"
FAILSAFE="$(get_value "$VEHICLE_STATUS" "failsafe")"
GCS_LOST="$(get_value "$VEHICLE_STATUS" "gcs_connection_lost")"
PX4_PREFLIGHT="$(get_value "$VEHICLE_STATUS" "pre_flight_checks_pass")"

printf "Arming state          : %s\n" "${ARMING_STATE:-unavailable}"
printf "Navigation state      : %s\n" "${NAV_STATE:-unavailable}"
printf "Failsafe              : %s\n" "${FAILSAFE:-unavailable}"
printf "GCS connection lost   : %s\n" "${GCS_LOST:-unavailable}"
printf "PX4 preflight passed  : %s\n" "${PX4_PREFLIGHT:-unavailable}"

if [[ -z "$ARMING_STATE" ]]; then
  add_reason "VehicleStatus topic is unavailable."
elif [[ "$ARMING_STATE" != "1" ]]; then
  add_reason "Vehicle is not disarmed."
fi

[[ "$FAILSAFE" == "false" ]] ||
  add_reason "PX4 failsafe is active or unavailable."

[[ "$GCS_LOST" == "false" ]] ||
  add_reason "QGroundControl is disconnected."

[[ "$PX4_PREFLIGHT" == "true" ]] ||
  add_reason "PX4 preflight checks have not passed."

echo
echo "========== LOCAL POSITION =========="

LOCAL_POSITION="$(
  get_topic_once /fmu/out/vehicle_local_position || true
)"

XY_VALID="$(get_value "$LOCAL_POSITION" "xy_valid")"
Z_VALID="$(get_value "$LOCAL_POSITION" "z_valid")"
V_XY_VALID="$(get_value "$LOCAL_POSITION" "v_xy_valid")"
V_Z_VALID="$(get_value "$LOCAL_POSITION" "v_z_valid")"
HEADING_GOOD="$(get_value "$LOCAL_POSITION" "heading_good_for_control")"
XY_GLOBAL="$(get_value "$LOCAL_POSITION" "xy_global")"
Z_GLOBAL="$(get_value "$LOCAL_POSITION" "z_global")"
DEAD_RECKONING="$(get_value "$LOCAL_POSITION" "dead_reckoning")"

printf "XY position valid     : %s\n" "${XY_VALID:-unavailable}"
printf "Z position valid      : %s\n" "${Z_VALID:-unavailable}"
printf "XY velocity valid     : %s\n" "${V_XY_VALID:-unavailable}"
printf "Z velocity valid      : %s\n" "${V_Z_VALID:-unavailable}"
printf "Heading good          : %s\n" "${HEADING_GOOD:-unavailable}"
printf "Global XY reference   : %s\n" "${XY_GLOBAL:-unavailable}"
printf "Global Z reference    : %s\n" "${Z_GLOBAL:-unavailable}"
printf "Dead reckoning        : %s\n" "${DEAD_RECKONING:-unavailable}"

[[ "$XY_VALID" == "true" ]] ||
  add_reason "Horizontal position is invalid."

[[ "$Z_VALID" == "true" ]] ||
  add_reason "Vertical position is invalid."

[[ "$V_XY_VALID" == "true" ]] ||
  add_reason "Horizontal velocity is invalid."

[[ "$V_Z_VALID" == "true" ]] ||
  add_reason "Vertical velocity is invalid."

if [[ "$HEADING_GOOD" != "true" ]]; then
  add_warning "Heading is not currently marked good for control."
fi

[[ "$DEAD_RECKONING" == "false" ]] ||
  add_reason "Estimator is in dead-reckoning mode."

if [[ "$XY_GLOBAL" != "true" ]]; then
  add_warning "Global XY reference is not available."
fi

if [[ "$Z_GLOBAL" != "true" ]]; then
  add_warning "Global Z reference is not available."
fi

echo
echo "========== LAND DETECTOR =========="

LAND_STATUS="$(
  get_topic_once /fmu/out/vehicle_land_detected || true
)"

GROUND_CONTACT="$(get_value "$LAND_STATUS" "ground_contact")"
MAYBE_LANDED="$(get_value "$LAND_STATUS" "maybe_landed")"
LANDED="$(get_value "$LAND_STATUS" "landed")"
AT_REST="$(get_value "$LAND_STATUS" "at_rest")"
VERTICAL_MOVEMENT="$(get_value "$LAND_STATUS" "vertical_movement")"
HORIZONTAL_MOVEMENT="$(get_value "$LAND_STATUS" "horizontal_movement")"
ROTATIONAL_MOVEMENT="$(get_value "$LAND_STATUS" "rotational_movement")"

printf "Ground contact        : %s\n" "${GROUND_CONTACT:-unavailable}"
printf "Maybe landed          : %s\n" "${MAYBE_LANDED:-unavailable}"
printf "Landed                : %s\n" "${LANDED:-unavailable}"
printf "At rest               : %s\n" "${AT_REST:-unavailable}"
printf "Vertical movement     : %s\n" "${VERTICAL_MOVEMENT:-unavailable}"
printf "Horizontal movement   : %s\n" "${HORIZONTAL_MOVEMENT:-unavailable}"
printf "Rotational movement   : %s\n" "${ROTATIONAL_MOVEMENT:-unavailable}"

[[ "$LANDED" == "true" ]] ||
  add_reason "PX4 does not detect the vehicle as landed."

[[ "$AT_REST" == "true" ]] ||
  add_reason "PX4 does not detect the vehicle as at rest."

echo
echo "========== POWER / THERMAL =========="

THROTTLED_RAW="$(
  vcgencmd get_throttled 2>/dev/null |
  sed -n 's/^throttled=//p'
)"

TEMP_RAW="$(
  vcgencmd measure_temp 2>/dev/null |
  sed -n "s/^temp=\([0-9.]*\).*/\1/p"
)"

printf "Throttle flags        : %s\n" "${THROTTLED_RAW:-unavailable}"
printf "Temperature           : %s°C\n" "${TEMP_RAW:-unavailable}"

if [[ "$THROTTLED_RAW" =~ ^0x[0-9A-Fa-f]+$ ]]; then
  THROTTLED_VALUE=$((THROTTLED_RAW))
  CURRENT_FLAGS=$((THROTTLED_VALUE & 0xF))
  HISTORY_FLAGS=$((THROTTLED_VALUE & 0xF0000))

  if (( CURRENT_FLAGS != 0 )); then
    add_reason "Raspberry Pi currently reports power or thermal throttling."
  fi

  if (( HISTORY_FLAGS != 0 )); then
    add_warning "Raspberry Pi recorded a previous power or thermal throttle event."
  fi
else
  add_warning "Raspberry Pi throttle status is unavailable."
fi

if [[ "$TEMP_RAW" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
  TEMP_INTEGER="${TEMP_RAW%%.*}"

  if (( TEMP_INTEGER >= 80 )); then
    add_reason "Raspberry Pi temperature is at or above 80°C."
  elif (( TEMP_INTEGER >= 75 )); then
    add_warning "Raspberry Pi temperature is at or above 75°C."
  fi
else
  add_warning "Raspberry Pi temperature is unavailable."
fi

echo
echo "=================================================="

if (( ${#WARNINGS[@]} > 0 )); then
  echo "WARNINGS:"
  for warning in "${WARNINGS[@]}"; do
    echo "  - $warning"
  done
  echo
fi

if (( ${#REASONS[@]} == 0 )); then
  echo "PREFLIGHT RESULT: GO"
  echo "All automated preflight conditions passed."
  RESULT=0
else
  echo "PREFLIGHT RESULT: NO-GO"
  echo
  echo "Reasons:"
  for reason in "${REASONS[@]}"; do
    echo "  - $reason"
  done
  RESULT=1
fi

echo "=================================================="
echo

exit "$RESULT"
