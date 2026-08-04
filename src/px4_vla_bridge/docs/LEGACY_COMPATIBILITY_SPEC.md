# Legacy ROS Compatibility Specification

## Legacy interfaces

| Direction | Topic | Type |
|---|---|---|
| Publish | `sensor_data` | `std_msgs/msg/String` |
| Publish | `task_name` | `std_msgs/msg/String` |
| Publish | `gcs_sensor` | `std_msgs/msg/String` |
| Publish | `gcs_stats` | `std_msgs/msg/String` |
| Subscribe | `action` | `std_msgs/msg/String` |
| Subscribe | `takeoff` | `std_msgs/msg/Bool` |

## sensor_data

Exactly 10 comma-separated fields:

1. GPS latitude in degrees
2. GPS longitude in degrees
3. Relative altitude in metres
4. Local North position in metres
5. Local East position in metres
6. Local altitude in metres, equal to `-z`
7. Heading in degrees
8. Target North position
9. Target East position
10. Target Down position

Field count and order must not change.

## Full sensor snapshot

The legacy program internally stores 25 fields: accelerometer, gyroscope, magnetometer, GPS, heading, attitude, EKF status and local NED position.

The new `sensor_data_full` topic may expose all 25 fields without changing `sensor_data`.

## Commands

### action

`action` format: `x,y,z,heading`

The fields preserve the semantics of the legacy ArduPilot supervisor:

1. `x`: North-axis horizontal velocity intent
2. `y`: East-axis horizontal velocity intent
3. `z`: legacy vertical intent field
4. `heading`: relative heading increment in degrees

The legacy implementation multiplied `x`, `y`, and `z` by a gain before
constructing a Local NED velocity command. It accumulated `heading` in
degrees and converted the resulting absolute heading to radians before
sending it to MAVLink.

Although the legacy implementation parsed and scaled `z`, its final
MAVLink command used a vertical velocity of zero. The PX4 compatibility
layer must therefore not silently treat `z` as a verified vertical
velocity command.

The four values are control intents, not absolute Local NED waypoint
coordinates.

### takeoff

`takeoff` uses a Boolean message.

`true` represents a request to begin the takeoff mission. It must pass
through the PX4 VLA start gate and flight state machine. It must not
directly arm PX4, switch flight mode, or publish a trajectory setpoint.

`false` does not currently represent a landing command.

Neither command may bypass the PX4 VLA flight state machine.

## Known missing exact PX4 mappings

- RAW_IMU magnetometer x, y and z
- EKF velocity variance
- EKF horizontal position variance
- EKF vertical position variance
- EKF compass variance
- EKF terrain altitude variance

Missing values must not be silently replaced with unrelated data.
