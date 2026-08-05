from pathlib import Path

"""Tests for the read-only legacy telemetry ROS node."""

import json
import math

import pytest
from std_msgs.msg import String
from px4_msgs.msg import (
    BatteryStatus,
    SensorCombined,
    SensorGps,
    VehicleAttitude,
    VehicleLocalPosition,
    VehicleStatus,
)

from px4_vla_bridge.legacy_schema import LEGACY_TASK_NAME
from px4_vla_bridge.legacy_telemetry import LegacyTelemetrySnapshot
from px4_vla_bridge.legacy_telemetry_node import LegacyTelemetryNode


class FakeLogger:
    def __init__(self):
        self.warnings = []

    def warning(self, message, **kwargs):
        self.warnings.append(message)


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeNode:
    PUBLISH_RATE_HZ = LegacyTelemetryNode.PUBLISH_RATE_HZ

    SENSOR_COMBINED_TIMEOUT_SEC = (
        LegacyTelemetryNode.SENSOR_COMBINED_TIMEOUT_SEC
    )
    ATTITUDE_TIMEOUT_SEC = LegacyTelemetryNode.ATTITUDE_TIMEOUT_SEC
    GPS_TIMEOUT_SEC = LegacyTelemetryNode.GPS_TIMEOUT_SEC
    LOCAL_POSITION_TIMEOUT_SEC = (
        LegacyTelemetryNode.LOCAL_POSITION_TIMEOUT_SEC
    )
    BATTERY_TIMEOUT_SEC = LegacyTelemetryNode.BATTERY_TIMEOUT_SEC
    VEHICLE_STATUS_TIMEOUT_SEC = (
        LegacyTelemetryNode.VEHICLE_STATUS_TIMEOUT_SEC
    )
    COMMAND_STATUS_TIMEOUT_SEC = (
        LegacyTelemetryNode.COMMAND_STATUS_TIMEOUT_SEC
    )

    _all_finite = staticmethod(LegacyTelemetryNode._all_finite)
    _is_fresh = staticmethod(LegacyTelemetryNode._is_fresh)
    _sensor_data_ready = LegacyTelemetryNode._sensor_data_ready
    _gcs_sensor_ready = LegacyTelemetryNode._gcs_sensor_ready
    _command_is_fresh = LegacyTelemetryNode._command_is_fresh

    def __init__(self):
        self.snapshot = LegacyTelemetrySnapshot()
        self.logger = FakeLogger()
        self.now_sec = 100.0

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

    def _now_seconds(self):
        return self.now_sec

    def get_logger(self):
        return self.logger


def test_px4_topic_builder():
    assert LegacyTelemetryNode._px4_topic(
        'out/sensor_combined'
    ) == '/fmu/out/sensor_combined'


def test_versioned_topic_builder():
    version = int(getattr(VehicleStatus, 'MESSAGE_VERSION', 0))
    expected = '/fmu/out/vehicle_status'

    if version > 0:
        expected += f'_v{version}'

    assert LegacyTelemetryNode._versioned_px4_topic(
        'out/vehicle_status',
        VehicleStatus,
    ) == expected


@pytest.mark.parametrize(
    ('values', 'expected'),
    [
        ((1.0, 2.0, 3.0), True),
        ((0, -1, 2), True),
        ((math.nan,), False),
        ((math.inf,), False),
        ((None,), False),
        (('not-a-number',), False),
    ],
)
def test_all_finite(values, expected):
    assert LegacyTelemetryNode._all_finite(values) is expected


def test_sensor_combined_callback_updates_snapshot():
    node = FakeNode()
    msg = SensorCombined()
    msg.accelerometer_m_s2 = [9.80665, 0.0, -9.80665]
    msg.gyro_rad = [1.0, 0.0, -1.0]

    LegacyTelemetryNode._sensor_combined_callback(node, msg)

    assert node.snapshot.raw_accel_x == pytest.approx(1000.0)
    assert node.snapshot.raw_accel_y == pytest.approx(0.0)
    assert node.snapshot.raw_accel_z == pytest.approx(-1000.0)
    assert node.snapshot.raw_gyro_x == pytest.approx(1000.0)
    assert node.snapshot.raw_gyro_y == pytest.approx(0.0)
    assert node.snapshot.raw_gyro_z == pytest.approx(-1000.0)
    assert node.sensor_combined_valid is True
    assert node.sensor_combined_last_update_sec == pytest.approx(100.0)


def test_sensor_combined_rejects_non_finite_data():
    node = FakeNode()
    node.snapshot.raw_accel_x = 123.0

    msg = SensorCombined()
    msg.accelerometer_m_s2 = [math.nan, 0.0, 0.0]
    msg.gyro_rad = [0.0, 0.0, 0.0]

    LegacyTelemetryNode._sensor_combined_callback(node, msg)

    assert node.snapshot.raw_accel_x == 123.0
    assert node.sensor_combined_valid is False
    assert node.logger.warnings


def test_attitude_callback_updates_snapshot():
    node = FakeNode()
    msg = VehicleAttitude()
    msg.q = [
        math.cos(math.pi / 4.0),
        0.0,
        0.0,
        math.sin(math.pi / 4.0),
    ]

    LegacyTelemetryNode._vehicle_attitude_callback(node, msg)

    assert node.snapshot.roll_rad == pytest.approx(0.0)
    assert node.snapshot.pitch_rad == pytest.approx(0.0)
    assert node.snapshot.yaw_rad == pytest.approx(math.pi / 2.0)
    assert node.attitude_valid is True
    assert node.attitude_last_update_sec == pytest.approx(100.0)


def test_attitude_callback_rejects_zero_quaternion():
    node = FakeNode()
    node.snapshot.yaw_rad = 0.75

    msg = VehicleAttitude()
    msg.q = [0.0, 0.0, 0.0, 0.0]

    LegacyTelemetryNode._vehicle_attitude_callback(node, msg)

    assert node.snapshot.yaw_rad == 0.75
    assert node.attitude_valid is False
    assert node.logger.warnings


def test_gps_callback_rejects_invalid_fix():
    node = FakeNode()
    node.snapshot.gps_lat_deg = 25.0
    node.snapshot.gps_lon_deg = 121.0

    msg = SensorGps()
    msg.fix_type = 0
    msg.latitude_deg = 24.0
    msg.longitude_deg = 120.0
    msg.satellites_used = 3

    LegacyTelemetryNode._sensor_gps_callback(node, msg)

    assert node.snapshot.gps_lat_deg == 25.0
    assert node.snapshot.gps_lon_deg == 121.0
    assert node.gps_valid is False
    assert node.logger.warnings


def test_gps_callback_accepts_valid_fix():
    node = FakeNode()

    msg = SensorGps()
    msg.fix_type = 3
    msg.latitude_deg = 25.0478
    msg.longitude_deg = 121.5319
    msg.satellites_used = 12

    LegacyTelemetryNode._sensor_gps_callback(node, msg)

    assert node.snapshot.gps_lat_deg == pytest.approx(25.0478)
    assert node.snapshot.gps_lon_deg == pytest.approx(121.5319)
    assert node.snapshot.satellites_used == 12
    assert node.gps_valid is True
    assert node.gps_last_update_sec == pytest.approx(100.0)


def test_local_position_callback_rejects_invalid_estimate():
    node = FakeNode()
    node.snapshot.local_north_m = 8.0

    msg = VehicleLocalPosition()
    msg.xy_valid = False
    msg.z_valid = True
    msg.x = 100.0
    msg.y = 200.0
    msg.z = -10.0
    msg.heading = 0.0

    LegacyTelemetryNode._vehicle_local_position_callback(node, msg)

    assert node.snapshot.local_north_m == 8.0
    assert node.local_position_valid is False
    assert node.logger.warnings


def test_local_position_callback_updates_snapshot():
    node = FakeNode()

    msg = VehicleLocalPosition()
    msg.xy_valid = True
    msg.z_valid = True
    msg.x = 2.5
    msg.y = -1.5
    msg.z = -3.0
    msg.heading = -math.pi / 2.0

    LegacyTelemetryNode._vehicle_local_position_callback(node, msg)

    assert node.snapshot.local_north_m == pytest.approx(2.5)
    assert node.snapshot.local_east_m == pytest.approx(-1.5)
    assert node.snapshot.local_altitude_m == pytest.approx(3.0)
    assert node.snapshot.relative_altitude_m == pytest.approx(3.0)
    assert node.snapshot.heading_deg == pytest.approx(270.0)
    assert node.local_position_valid is True
    assert node.local_position_last_update_sec == pytest.approx(100.0)


def test_battery_callback_rejects_disconnected_battery():
    node = FakeNode()
    node.snapshot.battery_voltage_v = 15.0

    msg = BatteryStatus()
    msg.connected = False
    msg.voltage_v = 1.0
    msg.current_a = 2.0

    LegacyTelemetryNode._battery_status_callback(node, msg)

    assert node.snapshot.battery_voltage_v == 15.0
    assert node.battery_valid is False
    assert node.logger.warnings


def test_battery_callback_updates_snapshot():
    node = FakeNode()

    msg = BatteryStatus()
    msg.connected = True
    msg.voltage_v = 16.4
    msg.current_a = 3.2

    LegacyTelemetryNode._battery_status_callback(node, msg)

    assert node.snapshot.battery_voltage_v == pytest.approx(16.4)
    assert node.snapshot.battery_current_a == pytest.approx(3.2)
    assert node.battery_valid is True
    assert node.battery_last_update_sec == pytest.approx(100.0)


def test_vehicle_status_callback_updates_flight_mode():
    node = FakeNode()
    msg = VehicleStatus()
    msg.nav_state = 14

    LegacyTelemetryNode._vehicle_status_callback(node, msg)

    assert node.snapshot.flight_mode == 'GUIDED'
    assert node.vehicle_status_valid is True
    assert node.vehicle_status_last_update_sec == pytest.approx(100.0)


def test_readiness_requires_valid_and_fresh_telemetry():
    node = FakeNode()

    assert node._sensor_data_ready() is False
    assert node._gcs_sensor_ready() is False

    node.gps_valid = True
    node.local_position_valid = True
    node.gps_last_update_sec = 100.0
    node.local_position_last_update_sec = 100.0

    assert node._sensor_data_ready() is True
    assert node._gcs_sensor_ready() is False

    node.attitude_valid = True
    node.battery_valid = True
    node.vehicle_status_valid = True
    node.attitude_last_update_sec = 100.0
    node.battery_last_update_sec = 100.0
    node.vehicle_status_last_update_sec = 100.0

    assert node._gcs_sensor_ready() is True


def test_sensor_data_stops_when_local_position_is_stale():
    node = FakeNode()
    node.gps_valid = True
    node.local_position_valid = True
    node.gps_last_update_sec = 100.0
    node.local_position_last_update_sec = 100.0

    assert node._sensor_data_ready(now_sec=100.4) is True
    assert node._sensor_data_ready(now_sec=100.6) is False


def test_gcs_sensor_stops_when_attitude_is_stale():
    node = FakeNode()

    node.gps_valid = True
    node.local_position_valid = True
    node.attitude_valid = True
    node.battery_valid = True
    node.vehicle_status_valid = True

    node.gps_last_update_sec = 100.0
    node.local_position_last_update_sec = 100.0
    node.attitude_last_update_sec = 100.0
    node.battery_last_update_sec = 100.0
    node.vehicle_status_last_update_sec = 100.0

    assert node._gcs_sensor_ready(now_sec=100.4) is True
    assert node._gcs_sensor_ready(now_sec=100.6) is False


def test_is_fresh_rejects_missing_invalid_future_and_expired_data():
    assert LegacyTelemetryNode._is_fresh(
        valid=False,
        last_update_sec=100.0,
        timeout_sec=1.0,
        now_sec=100.0,
    ) is False

    assert LegacyTelemetryNode._is_fresh(
        valid=True,
        last_update_sec=None,
        timeout_sec=1.0,
        now_sec=100.0,
    ) is False

    assert LegacyTelemetryNode._is_fresh(
        valid=True,
        last_update_sec=101.0,
        timeout_sec=1.0,
        now_sec=100.0,
    ) is False

    assert LegacyTelemetryNode._is_fresh(
        valid=True,
        last_update_sec=98.0,
        timeout_sec=1.0,
        now_sec=100.0,
    ) is False

    assert LegacyTelemetryNode._is_fresh(
        valid=True,
        last_update_sec=99.5,
        timeout_sec=1.0,
        now_sec=100.0,
    ) is True


def test_publish_before_telemetry_ready_only_publishes_status_topics():
    node = FakeNode()
    node.sensor_data_pub = FakePublisher()
    node.task_name_pub = FakePublisher()
    node.gcs_sensor_pub = FakePublisher()
    node.gcs_stats_pub = FakePublisher()

    LegacyTelemetryNode._publish_legacy_topics(node)

    assert len(node.sensor_data_pub.messages) == 0
    assert len(node.gcs_sensor_pub.messages) == 0
    assert len(node.task_name_pub.messages) == 1
    assert len(node.gcs_stats_pub.messages) == 1


def test_publish_legacy_topics_builds_all_four_outputs():
    node = FakeNode()
    node.sensor_data_pub = FakePublisher()
    node.task_name_pub = FakePublisher()
    node.gcs_sensor_pub = FakePublisher()
    node.gcs_stats_pub = FakePublisher()

    node.snapshot.gps_lat_deg = 25.0
    node.snapshot.gps_lon_deg = 121.0
    node.snapshot.relative_altitude_m = 3.0
    node.snapshot.local_north_m = 1.0
    node.snapshot.local_east_m = 2.0
    node.snapshot.local_altitude_m = 3.0
    node.snapshot.heading_deg = 90.0
    node.snapshot.battery_voltage_v = 16.0
    node.snapshot.battery_current_a = 2.5
    node.snapshot.satellites_used = 10
    node.snapshot.flight_mode = 'GUIDED'

    node.gps_valid = True
    node.local_position_valid = True
    node.attitude_valid = True
    node.battery_valid = True
    node.vehicle_status_valid = True

    node.gps_last_update_sec = 100.0
    node.local_position_last_update_sec = 100.0
    node.attitude_last_update_sec = 100.0
    node.battery_last_update_sec = 100.0
    node.vehicle_status_last_update_sec = 100.0

    node.command_status_valid = True
    node.command_action_fresh = True
    node.command_status_last_update_sec = 100.0

    LegacyTelemetryNode._publish_legacy_topics(node)

    assert len(node.sensor_data_pub.messages) == 1
    assert len(node.task_name_pub.messages) == 1
    assert len(node.gcs_sensor_pub.messages) == 1
    assert len(node.gcs_stats_pub.messages) == 1

    sensor_fields = node.sensor_data_pub.messages[0].data.split(',')
    assert len(sensor_fields) == 10
    assert sensor_fields[:7] == [
        '25.0',
        '121.0',
        '3.0',
        '1.0',
        '2.0',
        '3.0',
        '90.0',
    ]

    assert node.task_name_pub.messages[0].data == LEGACY_TASK_NAME

    gcs_sensor = json.loads(node.gcs_sensor_pub.messages[0].data)
    fly_ctrl = gcs_sensor['Fly_ctrl']
    assert fly_ctrl['GPS']['lat'] == 25.0
    assert fly_ctrl['GPS']['lon'] == 121.0
    assert fly_ctrl['GPS']['num_sats'] == 10
    assert fly_ctrl['battery']['voltage'] == 16.0
    assert fly_ctrl['flight_mode']['mode'] == 'GUIDED'

    gcs_stats = json.loads(node.gcs_stats_pub.messages[0].data)
    assert gcs_stats == {
        'status': {
            'code': 500,
            'des': 'Normal',
        }
    }


def test_source_contains_no_px4_input_topic():
    source_path = (
        Path(__file__).resolve().parents[1]
        / 'px4_vla_bridge'
        / 'legacy_telemetry_node.py'
    )
    source = source_path.read_text(encoding='utf-8')

    assert '/fmu/in' not in source

def test_command_status_callback_accepts_fresh_action():
    node = FakeNode()
    msg = String()
    msg.data = json.dumps({
        'action_fresh': True,
        'action_state': 'FRESH',
    })

    LegacyTelemetryNode._command_status_callback(node, msg)

    assert node.command_status_valid is True
    assert node.command_action_fresh is True
    assert node.command_status_last_update_sec == pytest.approx(100.0)
    assert node._command_is_fresh(100.0) is True


@pytest.mark.parametrize(
    'payload',
    [
        'not-json',
        '[]',
        '{"action_state": "FRESH"}',
        '{"action_fresh": 1}',
        '{"action_fresh": "true"}',
    ],
)
def test_command_status_callback_rejects_invalid_payload(payload):
    node = FakeNode()
    msg = String()
    msg.data = payload

    LegacyTelemetryNode._command_status_callback(node, msg)

    assert node.command_status_valid is False
    assert node.command_action_fresh is False
    assert node.logger.warnings


def test_command_status_freshness_expires():
    node = FakeNode()
    node.command_status_valid = True
    node.command_action_fresh = True
    node.command_status_last_update_sec = 100.0

    assert node._command_is_fresh(102.0) is True
    assert node._command_is_fresh(102.001) is False


def test_gcs_stats_reports_timeout_before_command_status():
    node = FakeNode()
    node.sensor_data_pub = FakePublisher()
    node.task_name_pub = FakePublisher()
    node.gcs_sensor_pub = FakePublisher()
    node.gcs_stats_pub = FakePublisher()

    LegacyTelemetryNode._publish_legacy_topics(node)

    payload = json.loads(node.gcs_stats_pub.messages[0].data)
    assert payload == {
        'status': {
            'code': 501,
            'des': 'VLA does not send any command.',
        }
    }


def test_gcs_stats_reports_normal_for_fresh_action():
    node = FakeNode()
    node.sensor_data_pub = FakePublisher()
    node.task_name_pub = FakePublisher()
    node.gcs_sensor_pub = FakePublisher()
    node.gcs_stats_pub = FakePublisher()

    node.command_status_valid = True
    node.command_action_fresh = True
    node.command_status_last_update_sec = 100.0

    LegacyTelemetryNode._publish_legacy_topics(node)

    payload = json.loads(node.gcs_stats_pub.messages[0].data)
    assert payload == {
        'status': {
            'code': 500,
            'des': 'Normal',
        }
    }
