"""Exact schemas used by the supervisor's legacy ArduPilot ROS node."""

from __future__ import annotations

import json
import math
from typing import Any, Sequence


LEGACY_TASK_NAME = (
    'Fly to the target waypoint, going around any obstacles '
    'on the left or right.'
)

LEGACY_SENSOR_DATA_FIELDS = (
    'gps_lat_deg',
    'gps_lon_deg',
    'relative_altitude_m',
    'local_north_m',
    'local_east_m',
    'local_altitude_m',
    'heading_deg',
    'target_north_m',
    'target_east_m',
    'target_down_m',
)

LEGACY_FULL_SENSOR_FIELDS = (
    'raw_accel_x',
    'raw_accel_y',
    'raw_accel_z',
    'raw_gyro_x',
    'raw_gyro_y',
    'raw_gyro_z',
    'raw_mag_x',
    'raw_mag_y',
    'raw_mag_z',
    'gps_lat_deg',
    'gps_lon_deg',
    'relative_altitude_m',
    'heading_deg',
    'roll_rad',
    'pitch_rad',
    'yaw_deg',
    'ekf_flags',
    'ekf_velocity_variance',
    'ekf_horizontal_position_variance',
    'ekf_vertical_position_variance',
    'ekf_compass_variance',
    'ekf_terrain_altitude_variance',
    'local_north_m',
    'local_east_m',
    'local_altitude_m',
)

LEGACY_ACTION_FIELDS = (
    'x',
    'y',
    'z',
    'heading',
)

LEGACY_COPTER_MODES = {
    0: 'STABILIZE',
    1: 'ACRO',
    2: 'ALT_HOLD',
    3: 'AUTO',
    4: 'GUIDED',
    5: 'LOITER',
    6: 'RTL',
    7: 'CIRCLE',
    9: 'LAND',
    11: 'DRIFT',
    13: 'SPORT',
    14: 'FLIP',
    15: 'AUTOTUNE',
    16: 'POSHOLD',
    17: 'BRAKE',
    21: 'SMART_RTL',
}

GCS_STATUS_NORMAL = 500
GCS_STATUS_VLA_TIMEOUT = 501
GCS_DESCRIPTION_NORMAL = 'Normal'
GCS_DESCRIPTION_VLA_TIMEOUT = 'VLA does not send any command.'


def _comma_join(values: Sequence[Any], expected_count: int) -> str:
    if len(values) != expected_count:
        raise ValueError(
            f'Expected {expected_count} values, received {len(values)}.'
        )

    return ','.join(str(value) for value in values)


def build_legacy_sensor_data(values: Sequence[Any]) -> str:
    """Build the exact legacy 10-field sensor_data string."""
    return _comma_join(values, len(LEGACY_SENSOR_DATA_FIELDS))


def build_full_sensor_data(values: Sequence[Any]) -> str:
    """Build the new 25-field output without changing sensor_data."""
    return _comma_join(values, len(LEGACY_FULL_SENSOR_FIELDS))


def build_gcs_sensor(
    *,
    latitude: int | float = 0.0,
    longitude: int | float = 0.0,
    altitude_m: float = 0.0,
    satellites: int = 0,
    voltage_v: float = 0.0,
    current_a: float = 0.0,
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    yaw_rad: float = 0.0,
    flight_mode: str = 'STABILIZE',
) -> str:
    """Build the same JSON hierarchy used by the legacy gcs_sensor topic."""
    payload = {
        'Fly_ctrl': {
            'GPS': {
                'lat': latitude,
                'lon': longitude,
                'alt': altitude_m,
                'num_sats': satellites,
            },
            'battery': {
                'voltage': voltage_v,
                'current': current_a,
            },
            'att': {
                'roll': roll_rad,
                'pitch': pitch_rad,
                'yaw': yaw_rad,
            },
            'flight_mode': {
                'mode': flight_mode,
            },
        }
    }
    return json.dumps(payload)


def build_gcs_stats(*, code: int, description: str) -> str:
    """Build the exact legacy gcs_stats JSON hierarchy."""
    return json.dumps(
        {
            'status': {
                'code': int(code),
                'des': str(description),
            }
        }
    )


def build_normal_gcs_stats() -> str:
    return build_gcs_stats(
        code=GCS_STATUS_NORMAL,
        description=GCS_DESCRIPTION_NORMAL,
    )


def build_vla_timeout_gcs_stats() -> str:
    return build_gcs_stats(
        code=GCS_STATUS_VLA_TIMEOUT,
        description=GCS_DESCRIPTION_VLA_TIMEOUT,
    )


def parse_legacy_action(data: str) -> tuple[float, float, float, float]:
    """Parse legacy action data in x,y,z,heading order.

    This function only parses and validates data. It never controls PX4.
    """
    parts = data.split(',')
    if len(parts) != len(LEGACY_ACTION_FIELDS):
        raise ValueError(
            'Legacy action must contain exactly four comma-separated values: '
            'x,y,z,heading.'
        )

    try:
        values = tuple(float(part) for part in parts)
    except ValueError as exc:
        raise ValueError(
            'Legacy action contains a non-numeric value.'
        ) from exc

    if not all(math.isfinite(value) for value in values):
        raise ValueError(
            'Legacy action values must all be finite.'
        )

    return values


def parse_legacy_takeoff(value: Any) -> bool:
    """Accept only a real ROS Bool-style Python boolean."""
    if not isinstance(value, bool):
        raise TypeError('Legacy takeoff value must be bool.')
    return value
