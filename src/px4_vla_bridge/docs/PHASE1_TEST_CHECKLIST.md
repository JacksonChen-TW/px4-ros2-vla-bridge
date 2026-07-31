# Phase 1 SITL Test Checklist

## Safety gate

Do not use this package on a real vehicle until the complete SITL sequence has
passed repeatedly and a manual mode/kill-switch recovery path has been tested.

## Test A — Communication only

1. Start PX4 SITL.
2. Start `MicroXRCEAgent udp4 -p 8888`.
3. Start the Phase 1 bridge.
4. Confirm `/px4_vla/phase1/state` changes from `WAITING_PX4` to `READY`.
5. Do not call the start service yet.
6. Confirm the vehicle remains disarmed.

Expected result: communication is present, local NED is valid, and no flight
command is issued.

## Test B — Takeoff and hover

1. Keep QGroundControl connected.
2. Call:
   `ros2 service call /px4_vla_phase1/start std_srvs/srv/Trigger "{}"`
3. Observe:
   `PRESTREAM -> REQUEST_OFFBOARD -> REQUEST_ARM -> TAKEOFF -> HOVER`
4. Confirm altitude is approximately the configured height above the captured
   local starting point.
5. Confirm x/y remain close to the captured starting point.

Expected result: the vehicle remains in Offboard and holds the target position.

## Test C — Land

1. While in `HOVER`, call:
   `ros2 service call /px4_vla_phase1/land std_srvs/srv/Trigger "{}"`
2. Confirm PX4 changes to Land mode.
3. Confirm the vehicle lands and disarms.
4. Confirm the final state becomes `FINISHED`.

## Test D — Offboard loss

1. Take off and reach `HOVER`.
2. Stop the bridge with Ctrl+C.
3. Confirm PX4 executes the configured Offboard-loss failsafe.

Expected result depends on PX4 parameters `COM_OF_LOSS_T` and
`COM_OBL_RC_ACT`. Test this only in SITL first.

## Evidence to save

- Terminal output from the bridge.
- `ros2 topic echo /px4_vla/phase1/status`.
- QGroundControl flight-mode and altitude screenshots.
- PX4 ULog for each failed run.
