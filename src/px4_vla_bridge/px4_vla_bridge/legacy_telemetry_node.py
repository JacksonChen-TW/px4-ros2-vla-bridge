#!/usr/bin/env python3
"""Publish legacy ROS telemetry topics from PX4 uXRCE-DDS data."""

from __future__ import annotations

import json
import math

import rclpy
from px4_msgs.msg import (
    BatteryStatus,
    SensorCombined,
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

from px4_vla_bridge.legacy_schema import (
    LEGACY_TASK_NAME,
    build_gcs_sensor,
    build_legacy_sensor_data,
    build_normal_gcs_stats,
    build_vla_timeout_gcs_stats,
)
from px4_vla_bridge.legacy_telemetry import (
    LegacyTelemetrySnapshot,
    px4_nav_state_to_legacy_mode,
)


class LegacyTelemetryNode(Node):
    """Read PX4 telemetry and publish the supervisor's legacy interfaces."""

    PUBLISH_RATE_HZ = 30.0

    SENSOR_COMBINED_TIMEOUT_SEC = 0.5
    ATTITUDE_TIMEOUT_SEC = 0.5
    GPS_TIMEOUT_SEC = 2.0
    LOCAL_POSITION_TIMEOUT_SEC = 0.5
    BATTERY_TIMEOUT_SEC = 2.0
    VEHICLE_STATUS_TIMEOUT_SEC = 2.0
    COMMAND_STATUS_TIMEOUT_SEC = 2.0

    def __init__(self) -> None:
        super().__init__('legacy_telemetry')

        self.snapshot = LegacyTelemetrySnapshot()

        self.sensor_combined_valid = False
        self.attitude_valid = False
        self.gps_valid = False
        self.local_position_valid = False
        self.battery_valid = False
        self.vehicle_status_valid = False

        self.command_status_valid = False
        self.command_action_fresh = False
        self.command_status_last_update_sec = None

        self.sensor_combined_last_update_sec = None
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

        legacy_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.sensor_data_pub = self.create_publisher(
            String,
            'sensor_data',
            legacy_qos,
        )
        self.task_name_pub = self.create_publisher(
            String,
            'task_name',
            legacy_qos,
        )
        self.gcs_sensor_pub = self.create_publisher(
            String,
            'gcs_sensor',
            legacy_qos,
        )
        self.gcs_stats_pub = self.create_publisher(
            String,
            'gcs_stats',
            legacy_qos,
        )

        self.create_subscription(
            SensorCombined,
            self._versioned_px4_topic(
                'out/sensor_combined',
                SensorCombined,
            ),
            self._sensor_combined_callback,
            px4_qos,
        )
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
        self.create_subscription(
            String,
            '/px4_vla/legacy_command/status',
            self._command_status_callback,
            legacy_qos,
        )

        self.publish_timer = self.create_timer(
            1.0 / self.PUBLISH_RATE_HZ,
            self._publish_legacy_topics,
        )

        self.get_logger().info(
            'Legacy telemetry node started in read-only mode at 30 Hz.'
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
            return all(math.isfinite(float(value)) for value in values)
        except (TypeError, ValueError):
            return False

    def _now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds / 1_000_000_000.0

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

    def _sensor_combined_callback(self, msg: SensorCombined) -> None:
        acceleration = tuple(msg.accelerometer_m_s2)
        gyro = tuple(msg.gyro_rad)

        if not self._all_finite(acceleration + gyro):
            self.sensor_combined_valid = False
            self.get_logger().warning(
                'Ignored non-finite SensorCombined data.',
                throttle_duration_sec=5.0,
            )
            return

        try:
            self.snapshot.update_sensor_combined(acceleration, gyro)
            self.sensor_combined_valid = True
            self.sensor_combined_last_update_sec = self._now_seconds()
        except ValueError as exc:
            self.sensor_combined_valid = False
            self.get_logger().warning(
                f'Ignored invalid SensorCombined data: {exc}',
                throttle_duration_sec=5.0,
            )

    def _vehicle_attitude_callback(self, msg: VehicleAttitude) -> None:
        quaternion = tuple(msg.q)

        if not self._all_finite(quaternion):
            self.attitude_valid = False
            self.get_logger().warning(
                'Ignored non-finite VehicleAttitude quaternion.',
                throttle_duration_sec=5.0,
            )
            return

        try:
            self.snapshot.update_attitude(quaternion)
            self.attitude_valid = True
            self.attitude_last_update_sec = self._now_seconds()
        except ValueError as exc:
            self.attitude_valid = False
            self.get_logger().warning(
                f'Ignored invalid VehicleAttitude data: {exc}',
                throttle_duration_sec=5.0,
            )

    def _sensor_gps_callback(self, msg: SensorGps) -> None:
        if int(msg.fix_type) < 2:
            self.gps_valid = False
            self.get_logger().warning(
                'Ignored SensorGps data without a valid position fix.',
                throttle_duration_sec=5.0,
            )
            return

        values = (
            msg.latitude_deg,
            msg.longitude_deg,
        )

        if not self._all_finite(values):
            self.gps_valid = False
            self.get_logger().warning(
                'Ignored non-finite SensorGps position.',
                throttle_duration_sec=5.0,
            )
            return

        try:
            self.snapshot.update_gps(
                latitude_deg=msg.latitude_deg,
                longitude_deg=msg.longitude_deg,
                satellites_used=msg.satellites_used,
            )
            self.gps_valid = True
            self.gps_last_update_sec = self._now_seconds()
        except ValueError as exc:
            self.gps_valid = False
            self.get_logger().warning(
                f'Ignored invalid SensorGps data: {exc}',
                throttle_duration_sec=5.0,
            )

    def _vehicle_local_position_callback(
        self,
        msg: VehicleLocalPosition,
    ) -> None:
        if not msg.xy_valid or not msg.z_valid:
            self.local_position_valid = False
            self.get_logger().warning(
                'Ignored invalid VehicleLocalPosition estimate.',
                throttle_duration_sec=5.0,
            )
            return

        values = (
            msg.x,
            msg.y,
            msg.z,
            msg.heading,
        )

        if not self._all_finite(values):
            self.local_position_valid = False
            self.get_logger().warning(
                'Ignored non-finite VehicleLocalPosition data.',
                throttle_duration_sec=5.0,
            )
            return

        try:
            self.snapshot.update_local_position(
                north_m=msg.x,
                east_m=msg.y,
                down_m=msg.z,
                heading_rad=msg.heading,
            )
            self.local_position_valid = True
            self.local_position_last_update_sec = self._now_seconds()
        except ValueError as exc:
            self.local_position_valid = False
            self.get_logger().warning(
                f'Ignored invalid VehicleLocalPosition data: {exc}',
                throttle_duration_sec=5.0,
            )

    def _battery_status_callback(self, msg: BatteryStatus) -> None:
        if not msg.connected:
            self.battery_valid = False
            self.get_logger().warning(
                'Ignored disconnected BatteryStatus data.',
                throttle_duration_sec=5.0,
            )
            return

        values = (
            msg.voltage_v,
            msg.current_a,
        )

        if not self._all_finite(values):
            self.battery_valid = False
            self.get_logger().warning(
                'Ignored non-finite BatteryStatus data.',
                throttle_duration_sec=5.0,
            )
            return

        self.snapshot.battery_voltage_v = float(msg.voltage_v)
        self.snapshot.battery_current_a = float(msg.current_a)
        self.battery_valid = True
        self.battery_last_update_sec = self._now_seconds()

    def _vehicle_status_callback(self, msg: VehicleStatus) -> None:
        self.snapshot.flight_mode = px4_nav_state_to_legacy_mode(
            msg.nav_state
        )
        self.vehicle_status_valid = True
        self.vehicle_status_last_update_sec = self._now_seconds()

    def _sensor_data_ready(
        self,
        now_sec: float | None = None,
    ) -> bool:
        if now_sec is None:
            now_sec = self._now_seconds()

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
        )

    def _gcs_sensor_ready(
        self,
        now_sec: float | None = None,
    ) -> bool:
        if now_sec is None:
            now_sec = self._now_seconds()

        return (
            self._sensor_data_ready(now_sec)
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

    def _command_status_callback(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except (TypeError, ValueError, json.JSONDecodeError):
            self.command_status_valid = False
            self.command_action_fresh = False
            self.get_logger().warning(
                'Ignored malformed legacy command status JSON.'
            )
            return

        if not isinstance(payload, dict):
            self.command_status_valid = False
            self.command_action_fresh = False
            self.get_logger().warning(
                'Ignored legacy command status that is not an object.'
            )
            return

        action_fresh = payload.get('action_fresh')
        if not isinstance(action_fresh, bool):
            self.command_status_valid = False
            self.command_action_fresh = False
            self.get_logger().warning(
                'Ignored legacy command status without Boolean '
                'action_fresh.'
            )
            return

        self.command_status_valid = True
        self.command_action_fresh = action_fresh
        self.command_status_last_update_sec = self._now_seconds()

    def _command_is_fresh(
        self,
        now_sec: float | None = None,
    ) -> bool:
        if now_sec is None:
            now_sec = self._now_seconds()

        return (
            self.command_action_fresh
            and self._is_fresh(
                self.command_status_valid,
                self.command_status_last_update_sec,
                self.COMMAND_STATUS_TIMEOUT_SEC,
                now_sec,
            )
        )

    def _publish_legacy_topics(self) -> None:
        now_sec = self._now_seconds()

        task_name_msg = String()
        task_name_msg.data = LEGACY_TASK_NAME
        self.task_name_pub.publish(task_name_msg)

        gcs_stats_msg = String()
        if self._command_is_fresh(now_sec):
            gcs_stats_msg.data = build_normal_gcs_stats()
        else:
            gcs_stats_msg.data = build_vla_timeout_gcs_stats()
        self.gcs_stats_pub.publish(gcs_stats_msg)

        if self._sensor_data_ready(now_sec):
            sensor_data_msg = String()
            sensor_data_msg.data = build_legacy_sensor_data(
                self.snapshot.legacy_sensor_values()
            )
            self.sensor_data_pub.publish(sensor_data_msg)

        if self._gcs_sensor_ready(now_sec):
            gcs_sensor_msg = String()
            gcs_sensor_msg.data = build_gcs_sensor(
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
            )
            self.gcs_sensor_pub.publish(gcs_sensor_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LegacyTelemetryNode()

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
