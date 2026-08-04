"""Pure telemetry conversions for the legacy ROS compatibility layer."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence


MILLI_G_PER_M_S2 = 1000.0 / 9.80665
MILLIRAD_PER_RAD = 1000.0


PX4_NAV_STATE_TO_LEGACY_MODE = {
    0: 'STABILIZE',   # MANUAL
    1: 'ALT_HOLD',    # ALTCTL
    2: 'POSHOLD',     # POSCTL
    3: 'AUTO',        # AUTO_MISSION
    4: 'LOITER',      # AUTO_LOITER
    5: 'RTL',         # AUTO_RTL
    10: 'ACRO',
    14: 'GUIDED',     # OFFBOARD
    15: 'STABILIZE',
    17: 'GUIDED',     # AUTO_TAKEOFF
    18: 'LAND',       # AUTO_LAND
}


def _require_finite(values: Sequence[float], name: str) -> None:
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError(f'{name} must contain only finite values.')


def acceleration_m_s2_to_raw_mg(value: float) -> float:
    """Convert PX4 SI acceleration to MAVLink RAW_IMU milli-g units."""
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('Acceleration must be finite.')
    return value * MILLI_G_PER_M_S2


def gyro_rad_s_to_raw_millirad_s(value: float) -> float:
    """Convert PX4 angular rate to MAVLink RAW_IMU milliradian/s units."""
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('Angular rate must be finite.')
    return value * MILLIRAD_PER_RAD


def heading_rad_to_deg(value: float) -> float:
    """Convert NED heading to the legacy [0, 360) degree convention."""
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('Heading must be finite.')
    return math.degrees(value) % 360.0


def quaternion_to_euler(q: Sequence[float]) -> tuple[float, float, float]:
    """Convert PX4 Hamilton quaternion q(w,x,y,z) to roll, pitch and yaw."""
    if len(q) != 4:
        raise ValueError('Quaternion must contain exactly four values.')

    _require_finite(q, 'Quaternion')
    w, x, y, z = (float(value) for value in q)

    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm <= 1e-12:
        raise ValueError('Quaternion norm must be non-zero.')

    w, x, y, z = (value / norm for value in (w, x, y, z))

    sin_roll_cos_pitch = 2.0 * (w * x + y * z)
    cos_roll_cos_pitch = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll_cos_pitch, cos_roll_cos_pitch)

    sin_pitch = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sin_pitch)))

    sin_yaw_cos_pitch = 2.0 * (w * z + x * y)
    cos_yaw_cos_pitch = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw_cos_pitch, cos_yaw_cos_pitch)

    return roll, pitch, yaw


def px4_nav_state_to_legacy_mode(nav_state: int) -> str:
    """Map a PX4 navigation state to the nearest legacy Copter mode name."""
    return PX4_NAV_STATE_TO_LEGACY_MODE.get(int(nav_state), 'UNKNOWN')


@dataclass
class LegacyTelemetrySnapshot:
    """Latest converted values used to build legacy outbound messages."""

    raw_accel_x: float = 0.0
    raw_accel_y: float = 0.0
    raw_accel_z: float = 0.0
    raw_gyro_x: float = 0.0
    raw_gyro_y: float = 0.0
    raw_gyro_z: float = 0.0

    raw_mag_x: Optional[float] = None
    raw_mag_y: Optional[float] = None
    raw_mag_z: Optional[float] = None

    gps_lat_deg: float = 0.0
    gps_lon_deg: float = 0.0
    relative_altitude_m: float = 0.0
    heading_deg: float = 0.0

    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0

    ekf_flags: Optional[int] = None
    ekf_velocity_variance: Optional[float] = None
    ekf_horizontal_position_variance: Optional[float] = None
    ekf_vertical_position_variance: Optional[float] = None
    ekf_compass_variance: Optional[float] = None
    ekf_terrain_altitude_variance: Optional[float] = None

    local_north_m: float = 0.0
    local_east_m: float = 0.0
    local_altitude_m: float = 0.0

    target_north_m: float = 0.0
    target_east_m: float = 0.0
    target_down_m: float = 0.0

    battery_voltage_v: float = 0.0
    battery_current_a: float = 0.0
    satellites_used: int = 0
    flight_mode: str = 'UNKNOWN'

    def update_sensor_combined(
        self,
        accelerometer_m_s2: Sequence[float],
        gyro_rad_s: Sequence[float],
    ) -> None:
        if len(accelerometer_m_s2) != 3 or len(gyro_rad_s) != 3:
            raise ValueError('Accelerometer and gyro vectors must have 3 values.')

        _require_finite(accelerometer_m_s2, 'Accelerometer')
        _require_finite(gyro_rad_s, 'Gyroscope')

        self.raw_accel_x, self.raw_accel_y, self.raw_accel_z = (
            acceleration_m_s2_to_raw_mg(value)
            for value in accelerometer_m_s2
        )
        self.raw_gyro_x, self.raw_gyro_y, self.raw_gyro_z = (
            gyro_rad_s_to_raw_millirad_s(value)
            for value in gyro_rad_s
        )

    def update_attitude(self, q: Sequence[float]) -> None:
        self.roll_rad, self.pitch_rad, self.yaw_rad = quaternion_to_euler(q)

    def update_gps(
        self,
        latitude_deg: float,
        longitude_deg: float,
        satellites_used: int,
    ) -> None:
        _require_finite((latitude_deg, longitude_deg), 'GPS position')
        self.gps_lat_deg = float(latitude_deg)
        self.gps_lon_deg = float(longitude_deg)
        self.satellites_used = int(satellites_used)

    def update_local_position(
        self,
        north_m: float,
        east_m: float,
        down_m: float,
        heading_rad: float,
    ) -> None:
        _require_finite(
            (north_m, east_m, down_m, heading_rad),
            'Local position',
        )
        self.local_north_m = float(north_m)
        self.local_east_m = float(east_m)
        self.local_altitude_m = -float(down_m)
        self.relative_altitude_m = self.local_altitude_m
        self.heading_deg = heading_rad_to_deg(heading_rad)

    def legacy_sensor_values(self) -> tuple[float, ...]:
        """Return the exact 10-field sensor_data ordering."""
        return (
            self.gps_lat_deg,
            self.gps_lon_deg,
            self.relative_altitude_m,
            self.local_north_m,
            self.local_east_m,
            self.local_altitude_m,
            self.heading_deg,
            self.target_north_m,
            self.target_east_m,
            self.target_down_m,
        )

    def unavailable_full_fields(self) -> tuple[str, ...]:
        fields = (
            'raw_mag_x',
            'raw_mag_y',
            'raw_mag_z',
            'ekf_flags',
            'ekf_velocity_variance',
            'ekf_horizontal_position_variance',
            'ekf_vertical_position_variance',
            'ekf_compass_variance',
            'ekf_terrain_altitude_variance',
        )
        return tuple(name for name in fields if getattr(self, name) is None)
