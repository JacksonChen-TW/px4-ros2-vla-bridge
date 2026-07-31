# PX4 VLA Bridge — Phase 1

This package implements the minimum controlled flight path required before
adding telemetry migration, waypoints, SmolVLA, or Gemma4 E2B:

```text
WAITING_PX4
  -> READY
  -> PRESTREAM
  -> REQUEST_OFFBOARD
  -> REQUEST_ARM
  -> TAKEOFF
  -> HOVER
  -> LANDING
  -> FINISHED
```

On an error while armed, the node repeatedly requests PX4 Land mode.

## Design assumptions

- PX4 v1.14 or later using uXRCE-DDS.
- `px4_msgs` matches the exact PX4 firmware branch/message definitions.
- A multicopter with a valid local position estimate.
- Initial validation is performed in PX4 SITL.
- Position setpoints use PX4 NED coordinates: positive x is North, positive y
  is East, and positive z is Down.

The package captures the current local x/y/z when the start service is called.
A configured height of 3 m therefore becomes:

```text
target_z = captured_origin_z - 3.0
```

It does not assume that the vehicle starts at local `(0, 0, 0)`.

## Workspace layout

Place this package beside the matching `px4_msgs` package:

```text
~/px4_vla_ws/
└── src/
    ├── px4_msgs/
    └── px4_vla_bridge/
```

## Build

```bash
cd ~/px4_vla_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Replace `humble` with your installed ROS 2 distribution.

## SITL startup

Terminal 1 — PX4 SITL:

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500
```

Terminal 2 — uXRCE-DDS Agent:

```bash
MicroXRCEAgent udp4 -p 8888
```

Terminal 3 — verify PX4 topics:

```bash
source ~/px4_vla_ws/install/setup.bash
ros2 topic list | grep /fmu/
```

Terminal 4 — bridge:

```bash
source ~/px4_vla_ws/install/setup.bash
ros2 launch px4_vla_bridge phase1.launch.py
```

The expected initial state transition is:

```text
WAITING_PX4 -> READY
```

## Start, observe, and land

Start the flight:

```bash
ros2 service call /px4_vla_phase1/start std_srvs/srv/Trigger "{}"
```

Observe state and structured status:

```bash
ros2 topic echo /px4_vla/phase1/state
ros2 topic echo /px4_vla/phase1/status
```

Land:

```bash
ros2 service call /px4_vla_phase1/land std_srvs/srv/Trigger "{}"
```

Reset after a completed or failed test, only while disarmed:

```bash
ros2 service call /px4_vla_phase1/reset std_srvs/srv/Trigger "{}"
```

## Important topics

### PX4 inputs

- `/fmu/in/offboard_control_mode`
- `/fmu/in/trajectory_setpoint`
- `/fmu/in/vehicle_command`

### PX4 outputs

- `/fmu/out/vehicle_status`
- `/fmu/out/vehicle_local_position`
- `/fmu/out/vehicle_land_detected`
- `/fmu/out/vehicle_command_ack`

### Project status

- `/px4_vla/phase1/state`
- `/px4_vla/phase1/status`

## Why the node pre-streams

PX4 must receive the Offboard heartbeat before accepting the Offboard mode.
The node therefore publishes `OffboardControlMode` and a position setpoint for
the configured pre-stream duration before requesting the mode change.

## Why takeoff is a position setpoint

In this phase, takeoff is the first controlled Offboard position motion. Before
arming, the node holds the captured ground position. After PX4 confirms armed,
the setpoint changes to the captured x/y and the target NED z.

## Why landing uses PX4 Land mode

Landing and touchdown detection are safety-critical. Instead of lowering the
Offboard setpoint manually, the bridge sends `VEHICLE_CMD_NAV_LAND` and lets
PX4's landing controller and land detector manage descent and disarming.

## Version warning

The `px4_msgs` definitions used by ROS 2 must match the PX4 firmware. For a PX4
release, check out the corresponding `px4_msgs` release branch. For a custom PX4
build, synchronize the message definitions from that exact source tree.

## First test rule

Keep `auto_start: false`. Confirm the node reaches `READY` before calling the
start service. Keep QGroundControl or a tested RC/manual takeover path available.
