#!/usr/bin/env python3
"""Bridge_MAVLink GCS command and telemetry interface."""

from __future__ import annotations

import math

import rclpy
from px4_msgs.msg import (
    BatteryStatus,
    SensorGps,
    VehicleAttitude,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String

from px4_vla_bridge.bridge_schema import (
    BRIDGE_STATUS_WRITE_WAYPOINTS_FAIL,
    BRIDGE_STATUS_WRITE_WAYPOINTS_SUCCESS,
    build_flight_control_event,
    build_status_event,
    parse_arm_command,
    parse_bridge_command,
    parse_disarm_command,
    parse_decision_result,
    parse_mission_abort_command,
    parse_set_flight_mode_command,
    parse_take_off_command,
    parse_vlm_result,
    parse_write_waypoints_command,
)
from px4_vla_bridge.legacy_telemetry import LegacyTelemetrySnapshot


PX4_NAV_STATE_TO_BRIDGE_MODE = {
    0: 'STABILIZE',   # MANUAL
    1: 'ALT_HOLD',    # ALTCTL
    2: 'POSHOLD',     # POSCTL
    3: 'AUTO',        # PX4 native mission
    4: 'LOITER',      # HOLD / AUTO_LOITER
    5: 'RTL',         # AUTO_RTL
    10: 'ACRO',
    14: 'AUTO',       # OFFBOARD -> GCS AUTO
    17: 'AUTO',       # AUTO_TAKEOFF
    18: 'LAND',       # AUTO_LAND
}


class BridgeMavlinkNode(Node):
    """Publish the new /bridge_event telemetry interface."""

    PUBLISH_RATE_HZ = 10.0

    ATTITUDE_TIMEOUT_SEC = 0.5
    GPS_TIMEOUT_SEC = 2.0
    LOCAL_POSITION_TIMEOUT_SEC = 0.5
    BATTERY_TIMEOUT_SEC = 2.0
    VEHICLE_STATUS_TIMEOUT_SEC = 2.0

    def __init__(self) -> None:
        super().__init__('bridge_mavlink')

        self.snapshot = LegacyTelemetrySnapshot()

        self.attitude_valid = False
        self.gps_valid = False
        self.local_position_valid = False
        self.battery_valid = False
        self.vehicle_status_valid = False

        self.attitude_last_update_sec = None
        self.gps_last_update_sec = None
        self.local_position_last_update_sec = None
        self.battery_last_update_sec = None
        self.vehicle_status_last_update_sec = None

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        bridge_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.bridge_event_pub = self.create_publisher(
            String,
            '/bridge_event',
            bridge_qos,
        )

        self.create_subscription(
            String,
            '/bridge_cmd',
            self._bridge_cmd_callback,
            bridge_qos,
        )

        self.create_subscription(
            String,
            '/decision/result',
            self._decision_result_callback,
            bridge_qos,
        )

        self.create_subscription(
            String,
            '/vlm/result',
            self._vlm_result_callback,
            bridge_qos,
        )

        self.waypoints = []
        self.latest_decision = None
        self.latest_vlm_result = None

        self.create_subscription(
            VehicleAttitude,
            self._versioned_px4_topic(
                'out/vehicle_attitude',
                VehicleAttitude,
            ),
            self._vehicle_attitude_callback,
            px4_qos,
        )

        self.create_subscription(
            SensorGps,
            self._versioned_px4_topic(
                'out/vehicle_gps_position',
                SensorGps,
            ),
            self._sensor_gps_callback,
            px4_qos,
        )

        self.create_subscription(
            VehicleLocalPosition,
            self._versioned_px4_topic(
                'out/vehicle_local_position',
                VehicleLocalPosition,
            ),
            self._vehicle_local_position_callback,
            px4_qos,
        )

        self.create_subscription(
            BatteryStatus,
            self._versioned_px4_topic(
                'out/battery_status',
                BatteryStatus,
            ),
            self._battery_status_callback,
            px4_qos,
        )

        self.create_subscription(
            VehicleStatus,
            self._versioned_px4_topic(
                'out/vehicle_status',
                VehicleStatus,
            ),
            self._vehicle_status_callback,
            px4_qos,
        )

        self.publish_timer = self.create_timer(
            1.0 / self.PUBLISH_RATE_HZ,
            self._publish_bridge_event,
        )

        self.get_logger().info(
            f'Bridge_MAVLink node started at {self.PUBLISH_RATE_HZ:g} Hz.'
        )

    @staticmethod
    def _px4_topic(relative_name: str) -> str:
        return f'/fmu/{relative_name}'

    @classmethod
    def _versioned_px4_topic(
        cls,
        relative_name: str,
        message_type: type,
    ) -> str:
        version = int(getattr(message_type, 'MESSAGE_VERSION', 0))
        topic = cls._px4_topic(relative_name)

        if version > 0:
            return f'{topic}_v{version}'

        return topic

    @staticmethod
    def _all_finite(values) -> bool:
        try:
            return all(
                math.isfinite(float(value))
                for value in values
            )
        except (TypeError, ValueError):
            return False

    def _now_seconds(self) -> float:
        return (
            self.get_clock().now().nanoseconds
            / 1_000_000_000.0
        )

    @staticmethod
    def _is_fresh(
        valid: bool,
        last_update_sec: float | None,
        timeout_sec: float,
        now_sec: float,
    ) -> bool:
        if not valid or last_update_sec is None:
            return False

        age_sec = now_sec - last_update_sec

        return 0.0 <= age_sec <= timeout_sec

    def _vehicle_attitude_callback(
        self,
        msg: VehicleAttitude,
    ) -> None:
        quaternion = tuple(msg.q)

        if not self._all_finite(quaternion):
            self.attitude_valid = False
            return

        try:
            self.snapshot.update_attitude(quaternion)
        except ValueError:
            self.attitude_valid = False
            return

        self.attitude_valid = True
        self.attitude_last_update_sec = self._now_seconds()

    def _sensor_gps_callback(
        self,
        msg: SensorGps,
    ) -> None:
        if int(msg.fix_type) < 2:
            self.gps_valid = False
            return

        if not self._all_finite(
            (
                msg.latitude_deg,
                msg.longitude_deg,
            )
        ):
            self.gps_valid = False
            return

        try:
            self.snapshot.update_gps(
                latitude_deg=msg.latitude_deg,
                longitude_deg=msg.longitude_deg,
                satellites_used=msg.satellites_used,
            )
        except ValueError:
            self.gps_valid = False
            return

        self.gps_valid = True
        self.gps_last_update_sec = self._now_seconds()

    def _vehicle_local_position_callback(
        self,
        msg: VehicleLocalPosition,
    ) -> None:
        if not msg.xy_valid or not msg.z_valid:
            self.local_position_valid = False
            return

        values = (
            msg.x,
            msg.y,
            msg.z,
            msg.heading,
        )

        if not self._all_finite(values):
            self.local_position_valid = False
            return

        try:
            self.snapshot.update_local_position(
                north_m=msg.x,
                east_m=msg.y,
                down_m=msg.z,
                heading_rad=msg.heading,
            )
        except ValueError:
            self.local_position_valid = False
            return

        self.local_position_valid = True
        self.local_position_last_update_sec = (
            self._now_seconds()
        )

    def _battery_status_callback(
        self,
        msg: BatteryStatus,
    ) -> None:
        if not msg.connected:
            self.battery_valid = False
            return

        if not self._all_finite(
            (
                msg.voltage_v,
                msg.current_a,
            )
        ):
            self.battery_valid = False
            return

        self.snapshot.battery_voltage_v = float(
            msg.voltage_v
        )
        self.snapshot.battery_current_a = float(
            msg.current_a
        )

        self.battery_valid = True
        self.battery_last_update_sec = self._now_seconds()

    def _vehicle_status_callback(
        self,
        msg: VehicleStatus,
    ) -> None:
        self.snapshot.flight_mode = (
            PX4_NAV_STATE_TO_BRIDGE_MODE.get(
                int(msg.nav_state),
                'UNKNOWN',
            )
        )

        self.vehicle_status_valid = True
        self.vehicle_status_last_update_sec = (
            self._now_seconds()
        )

    def _telemetry_ready(
        self,
        now_sec: float,
    ) -> bool:
        return (
            self._is_fresh(
                self.gps_valid,
                self.gps_last_update_sec,
                self.GPS_TIMEOUT_SEC,
                now_sec,
            )
            and self._is_fresh(
                self.local_position_valid,
                self.local_position_last_update_sec,
                self.LOCAL_POSITION_TIMEOUT_SEC,
                now_sec,
            )
            and self._is_fresh(
                self.attitude_valid,
                self.attitude_last_update_sec,
                self.ATTITUDE_TIMEOUT_SEC,
                now_sec,
            )
            and self._is_fresh(
                self.battery_valid,
                self.battery_last_update_sec,
                self.BATTERY_TIMEOUT_SEC,
                now_sec,
            )
            and self._is_fresh(
                self.vehicle_status_valid,
                self.vehicle_status_last_update_sec,
                self.VEHICLE_STATUS_TIMEOUT_SEC,
                now_sec,
            )
        )

    def _publish_status(
        self,
        code: int,
        description: str,
    ) -> None:
        msg = String()
        msg.data = build_status_event(
            code=code,
            description=description,
        )
        self.bridge_event_pub.publish(msg)

    def _decision_result_callback(
        self,
        msg: String,
    ) -> None:
        try:
            decision = parse_decision_result(msg.data)
        except ValueError as exc:
            self.get_logger().warning(
                f'decision result rejected: {exc}'
            )
            return

        self.latest_decision = decision

        self.get_logger().info(
            f'Depth decision received: {decision}'
        )

    def _vlm_result_callback(
        self,
        msg: String,
    ) -> None:
        try:
            dx, dy, dz, dyaw = parse_vlm_result(msg.data)
        except ValueError as exc:
            self.get_logger().warning(
                f'vlm result rejected: {exc}'
            )
            return

        self.latest_vlm_result = (
            dx,
            dy,
            dz,
            dyaw,
        )

        self.get_logger().info(
            'VLM result received: '
            f'dx={dx:g}, '
            f'dy={dy:g}, '
            f'dz={dz:g}, '
            f'dyaw={dyaw:g}'
        )

    def _bridge_cmd_callback(
        self,
        msg: String,
    ) -> None:
        try:
            payload = parse_bridge_command(msg.data)
        except ValueError as exc:
            self.get_logger().warning(
                f'bridge_cmd rejected: {exc}'
            )
            return

        command = payload['cmd']

        if command == 'write_waypoints':
            try:
                waypoints = parse_write_waypoints_command(
                    msg.data
                )
            except ValueError as exc:
                self.get_logger().warning(
                    f'write_waypoints rejected: {exc}'
                )
                self._publish_status(
                    BRIDGE_STATUS_WRITE_WAYPOINTS_FAIL,
                    'write_waypoints fail',
                )
                return

            self.waypoints = waypoints

            self.get_logger().info(
                f'Accepted {len(waypoints)} waypoint(s).'
            )

            self._publish_status(
                BRIDGE_STATUS_WRITE_WAYPOINTS_SUCCESS,
                'write_waypoints success',
            )
            return

        try:
            if command == 'set_flight_mode':
                mode = parse_set_flight_mode_command(
                    msg.data
                )
                self.get_logger().info(
                    'Validated set_flight_mode command '
                    f'for mode {mode}; execution is not enabled.'
                )
                return

            if command == 'mission_abort':
                parse_mission_abort_command(msg.data)
                self.get_logger().info(
                    'Validated mission_abort command; '
                    'execution is not enabled.'
                )
                return

            if command == 'arm':
                parse_arm_command(msg.data)
                self.get_logger().info(
                    'Validated arm command; '
                    'execution is not enabled.'
                )
                return

            if command == 'disarm':
                parse_disarm_command(msg.data)
                self.get_logger().info(
                    'Validated disarm command; '
                    'execution is not enabled.'
                )
                return

            if command == 'take_off':
                altitude_m = parse_take_off_command(
                    msg.data
                )
                self.get_logger().info(
                    'Validated take_off command '
                    f'at {altitude_m:g} m; '
                    'execution is not enabled.'
                )
                return

        except ValueError as exc:
            self.get_logger().warning(
                f'{command} rejected: {exc}'
            )
            return

        self.get_logger().warning(
            f'Unsupported bridge command: {command}'
        )

    def _publish_bridge_event(self) -> None:
        now_sec = self._now_seconds()

        if not self._telemetry_ready(now_sec):
            return

        try:
            payload = build_flight_control_event(
                latitude=self.snapshot.gps_lat_deg,
                longitude=self.snapshot.gps_lon_deg,
                altitude_m=self.snapshot.relative_altitude_m,
                satellites=self.snapshot.satellites_used,
                voltage_v=self.snapshot.battery_voltage_v,
                current_a=self.snapshot.battery_current_a,
                roll_rad=self.snapshot.roll_rad,
                pitch_rad=self.snapshot.pitch_rad,
                yaw_rad=self.snapshot.yaw_rad,
                flight_mode=self.snapshot.flight_mode,
                obstacle_avoidance=False,
            )
        except (TypeError, ValueError):
            return

        msg = String()
        msg.data = payload
        self.bridge_event_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BridgeMavlinkNode()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
