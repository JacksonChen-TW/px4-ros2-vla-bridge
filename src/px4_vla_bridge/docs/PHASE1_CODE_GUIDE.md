# Phase 1 Code Guide

## 1. Why this phase is a separate ROS 2 package

The supervisor's ArduPilot node combines MAVLink transport, telemetry, GCS
formatting, AI actions, timers, and flight commands in one class. Phase 1
deliberately extracts only the smallest PX4 control path. This gives us one
place to prove that PX4 communication, mode switching, arming, position
control, hover, and landing work before any AI is allowed to participate.

## 2. `Phase1State`

`Phase1State` gives every transition a name. It prevents control decisions from
being hidden inside unrelated subscriber callbacks.

- `WAITING_PX4`: no valid status/local position yet.
- `READY`: communication and NED position are valid; no command is sent.
- `PRESTREAM`: send Offboard heartbeat and a ground hold setpoint.
- `REQUEST_OFFBOARD`: ask PX4 to enter Offboard and verify `VehicleStatus`.
- `REQUEST_ARM`: ask PX4 to arm and verify `VehicleStatus`.
- `TAKEOFF`: move the NED z target upward while holding captured x/y.
- `HOVER`: keep publishing the same position target.
- `LANDING`: request PX4 Land mode and wait for disarm.
- `FINISHED`: one Phase 1 flight is complete.
- `ERROR`: request PX4 Land mode while armed.

## 3. Why Offboard is pre-streamed

PX4 treats `OffboardControlMode` as a proof-of-life signal. The node sends it
before requesting Offboard. The first setpoint is the captured ground position,
so entering Offboard does not immediately command an altitude jump.

## 4. Why the origin is captured

The code stores:

```text
origin_x = current local x
origin_y = current local y
origin_z = current local z
target_z = origin_z - takeoff_height
```

PX4 uses NED coordinates, where a smaller z means a higher altitude. Capturing
the origin lets the aircraft start at any valid local position rather than
assuming local x/y/z are exactly zero.

## 5. Why commands are verified

A published command is only a request. The state machine does not assume it
worked. It checks:

- `VehicleStatus.nav_state` for Offboard.
- `VehicleStatus.arming_state` for armed/disarmed.
- `VehicleLocalPosition` for altitude and vertical speed.
- `VehicleLandDetected` and arming state for landing completion.
- `VehicleCommandAck` for diagnostic logs.

Commands are retried at a bounded rate until the corresponding status changes
or a timeout occurs.

## 6. Why hover needs a stability gate

Crossing the target altitude once does not mean the aircraft has settled.
`StabilityGate` requires both altitude error and vertical speed to remain
inside tolerance for consecutive control cycles before `TAKEOFF -> HOVER`.

## 7. Why landing is not an Offboard descent

The bridge sends `VEHICLE_CMD_NAV_LAND`. PX4 then owns descent, ground-effect
handling, touchdown detection, and normal auto-disarm. This is safer and easier
to validate than manually lowering z in the first phase.

## 8. What is intentionally absent

Phase 1 does not include:

- supervisor telemetry migration,
- waypoint navigation,
- SmolVLA,
- Gemma4 E2B,
- GCS JSON compatibility,
- velocity/body-frame AI commands,
- full mission state machine.

Those are added only after the Phase 1 SITL checklist passes.
