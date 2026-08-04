import math

import pytest

from px4_vla_bridge.legacy_telemetry import (
    LegacyTelemetrySnapshot,
    acceleration_m_s2_to_raw_mg,
    gyro_rad_s_to_raw_millirad_s,
    heading_rad_to_deg,
    px4_nav_state_to_legacy_mode,
    quaternion_to_euler,
)


def test_acceleration_one_g_is_1000_milli_g():
    assert acceleration_m_s2_to_raw_mg(9.80665) == pytest.approx(1000.0)


def test_gyro_one_rad_per_second_is_1000_millirad_per_second():
    assert gyro_rad_s_to_raw_millirad_s(1.0) == pytest.approx(1000.0)


@pytest.mark.parametrize(
    ('heading_rad', 'expected_deg'),
    [
        (0.0, 0.0),
        (math.pi / 2.0, 90.0),
        (-math.pi / 2.0, 270.0),
        (2.0 * math.pi, 0.0),
    ],
)
def test_heading_is_wrapped_to_zero_to_360(heading_rad, expected_deg):
    assert heading_rad_to_deg(heading_rad) == pytest.approx(expected_deg)


def test_quaternion_identity_returns_zero_euler_angles():
    roll, pitch, yaw = quaternion_to_euler((1.0, 0.0, 0.0, 0.0))

    assert roll == pytest.approx(0.0)
    assert pitch == pytest.approx(0.0)
    assert yaw == pytest.approx(0.0)


def test_quaternion_is_normalized_before_conversion():
    roll, pitch, yaw = quaternion_to_euler((2.0, 0.0, 0.0, 0.0))

    assert roll == pytest.approx(0.0)
    assert pitch == pytest.approx(0.0)
    assert yaw == pytest.approx(0.0)


def test_quaternion_yaw_rotation():
    half = math.pi / 4.0
    roll, pitch, yaw = quaternion_to_euler(
        (math.cos(half), 0.0, 0.0, math.sin(half))
    )

    assert roll == pytest.approx(0.0)
    assert pitch == pytest.approx(0.0)
    assert yaw == pytest.approx(math.pi / 2.0)


@pytest.mark.parametrize(
    'q',
    [
        (),
        (1.0, 0.0, 0.0),
        (1.0, 0.0, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0, 0.0),
        (math.nan, 0.0, 0.0, 0.0),
    ],
)
def test_quaternion_rejects_invalid_input(q):
    with pytest.raises(ValueError):
        quaternion_to_euler(q)


@pytest.mark.parametrize(
    ('nav_state', 'expected_mode'),
    [
        (0, 'STABILIZE'),
        (1, 'ALT_HOLD'),
        (2, 'POSHOLD'),
        (3, 'AUTO'),
        (4, 'LOITER'),
        (5, 'RTL'),
        (10, 'ACRO'),
        (14, 'GUIDED'),
        (17, 'GUIDED'),
        (18, 'LAND'),
        (999, 'UNKNOWN'),
    ],
)
def test_nav_state_mapping(nav_state, expected_mode):
    assert px4_nav_state_to_legacy_mode(nav_state) == expected_mode


def test_snapshot_updates_sensor_combined_with_legacy_units():
    snapshot = LegacyTelemetrySnapshot()

    snapshot.update_sensor_combined(
        accelerometer_m_s2=(9.80665, 0.0, -9.80665),
        gyro_rad_s=(1.0, 0.0, -1.0),
    )

    assert snapshot.raw_accel_x == pytest.approx(1000.0)
    assert snapshot.raw_accel_y == pytest.approx(0.0)
    assert snapshot.raw_accel_z == pytest.approx(-1000.0)
    assert snapshot.raw_gyro_x == pytest.approx(1000.0)
    assert snapshot.raw_gyro_y == pytest.approx(0.0)
    assert snapshot.raw_gyro_z == pytest.approx(-1000.0)


def test_snapshot_rejects_wrong_sensor_vector_lengths():
    snapshot = LegacyTelemetrySnapshot()

    with pytest.raises(ValueError):
        snapshot.update_sensor_combined((0.0, 0.0), (0.0, 0.0, 0.0))

    with pytest.raises(ValueError):
        snapshot.update_sensor_combined((0.0, 0.0, 0.0), (0.0, 0.0))


def test_snapshot_rejects_non_finite_sensor_values():
    snapshot = LegacyTelemetrySnapshot()

    with pytest.raises(ValueError):
        snapshot.update_sensor_combined(
            (math.nan, 0.0, 0.0),
            (0.0, 0.0, 0.0),
        )


def test_snapshot_updates_attitude():
    snapshot = LegacyTelemetrySnapshot()
    half = math.pi / 4.0

    snapshot.update_attitude(
        (math.cos(half), 0.0, 0.0, math.sin(half))
    )

    assert snapshot.roll_rad == pytest.approx(0.0)
    assert snapshot.pitch_rad == pytest.approx(0.0)
    assert snapshot.yaw_rad == pytest.approx(math.pi / 2.0)


def test_snapshot_updates_gps_in_decimal_degrees():
    snapshot = LegacyTelemetrySnapshot()

    snapshot.update_gps(
        latitude_deg=24.775844,
        longitude_deg=121.042378,
        satellites_used=12,
    )

    assert snapshot.gps_lat_deg == pytest.approx(24.775844)
    assert snapshot.gps_lon_deg == pytest.approx(121.042378)
    assert snapshot.satellites_used == 12


def test_snapshot_updates_local_position_and_heading():
    snapshot = LegacyTelemetrySnapshot()

    snapshot.update_local_position(
        north_m=1.5,
        east_m=-2.0,
        down_m=-3.0,
        heading_rad=-math.pi / 2.0,
    )

    assert snapshot.local_north_m == pytest.approx(1.5)
    assert snapshot.local_east_m == pytest.approx(-2.0)
    assert snapshot.local_altitude_m == pytest.approx(3.0)
    assert snapshot.relative_altitude_m == pytest.approx(3.0)
    assert snapshot.heading_deg == pytest.approx(270.0)


def test_legacy_sensor_values_preserve_exact_ten_field_order():
    snapshot = LegacyTelemetrySnapshot(
        gps_lat_deg=24.1,
        gps_lon_deg=121.2,
        relative_altitude_m=3.0,
        local_north_m=1.0,
        local_east_m=-2.0,
        local_altitude_m=3.0,
        heading_deg=90.0,
        target_north_m=34.0,
        target_east_m=-30.0,
        target_down_m=0.0,
    )

    assert snapshot.legacy_sensor_values() == (
        24.1,
        121.2,
        3.0,
        1.0,
        -2.0,
        3.0,
        90.0,
        34.0,
        -30.0,
        0.0,
    )


def test_unavailable_full_fields_lists_all_missing_sources_by_default():
    snapshot = LegacyTelemetrySnapshot()

    assert snapshot.unavailable_full_fields() == (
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


def test_unavailable_full_fields_shrinks_when_values_are_supplied():
    snapshot = LegacyTelemetrySnapshot(
        raw_mag_x=1.0,
        raw_mag_y=2.0,
        raw_mag_z=3.0,
        ekf_flags=7,
        ekf_velocity_variance=0.1,
        ekf_horizontal_position_variance=0.2,
        ekf_vertical_position_variance=0.3,
        ekf_compass_variance=0.4,
        ekf_terrain_altitude_variance=0.5,
    )

    assert snapshot.unavailable_full_fields() == ()


@pytest.mark.parametrize(
    'value',
    [math.nan, math.inf, -math.inf],
)
def test_scalar_conversions_reject_non_finite_values(value):
    with pytest.raises(ValueError):
        acceleration_m_s2_to_raw_mg(value)

    with pytest.raises(ValueError):
        gyro_rad_s_to_raw_millirad_s(value)

    with pytest.raises(ValueError):
        heading_rad_to_deg(value)
