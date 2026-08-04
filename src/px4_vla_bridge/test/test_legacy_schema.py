import json

import pytest

from px4_vla_bridge.legacy_schema import (
    GCS_DESCRIPTION_NORMAL,
    GCS_DESCRIPTION_VLA_TIMEOUT,
    GCS_STATUS_NORMAL,
    GCS_STATUS_VLA_TIMEOUT,
    LEGACY_ACTION_FIELDS,
    LEGACY_FULL_SENSOR_FIELDS,
    LEGACY_SENSOR_DATA_FIELDS,
    LEGACY_TASK_NAME,
    build_full_sensor_data,
    build_gcs_sensor,
    build_legacy_sensor_data,
    build_normal_gcs_stats,
    build_vla_timeout_gcs_stats,
    parse_legacy_action,
    parse_legacy_takeoff,
)


def test_legacy_field_counts_are_locked():
    assert len(LEGACY_SENSOR_DATA_FIELDS) == 10
    assert len(LEGACY_FULL_SENSOR_FIELDS) == 25
    assert len(LEGACY_ACTION_FIELDS) == 4


def test_task_name_matches_legacy_program():
    assert LEGACY_TASK_NAME == (
        'Fly to the target waypoint, going around any obstacles '
        'on the left or right.'
    )


def test_sensor_data_preserves_order_and_string_format():
    values = [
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
    ]

    assert build_legacy_sensor_data(values) == (
        '24.1,121.2,3.0,1.0,-2.0,3.0,90.0,34.0,-30.0,0.0'
    )


@pytest.mark.parametrize('count', [0, 9, 11, 25])
def test_sensor_data_rejects_wrong_field_count(count):
    with pytest.raises(ValueError):
        build_legacy_sensor_data([0.0] * count)


def test_full_sensor_data_has_exactly_25_fields():
    text = build_full_sensor_data(list(range(25)))

    assert text == ','.join(str(value) for value in range(25))
    assert len(text.split(',')) == 25


def test_gcs_sensor_json_hierarchy_matches_legacy_program():
    text = build_gcs_sensor(
        latitude=247758440,
        longitude=1210423780,
        altitude_m=15.25,
        satellites=12,
        voltage_v=15.8,
        current_a=2.4,
        roll_rad=0.1,
        pitch_rad=-0.2,
        yaw_rad=1.5,
        flight_mode='GUIDED',
    )

    assert json.loads(text) == {
        'Fly_ctrl': {
            'GPS': {
                'lat': 247758440,
                'lon': 1210423780,
                'alt': 15.25,
                'num_sats': 12,
            },
            'battery': {
                'voltage': 15.8,
                'current': 2.4,
            },
            'att': {
                'roll': 0.1,
                'pitch': -0.2,
                'yaw': 1.5,
            },
            'flight_mode': {
                'mode': 'GUIDED',
            },
        }
    }


def test_normal_gcs_stats_matches_legacy_values():
    payload = json.loads(build_normal_gcs_stats())

    assert payload == {
        'status': {
            'code': GCS_STATUS_NORMAL,
            'des': GCS_DESCRIPTION_NORMAL,
        }
    }


def test_timeout_gcs_stats_matches_legacy_values():
    payload = json.loads(build_vla_timeout_gcs_stats())

    assert payload == {
        'status': {
            'code': GCS_STATUS_VLA_TIMEOUT,
            'des': GCS_DESCRIPTION_VLA_TIMEOUT,
        }
    }


def test_parse_legacy_action_preserves_xyzh_order():
    assert parse_legacy_action('1.5,-2,0.25,10') == (
        1.5,
        -2.0,
        0.25,
        10.0,
    )


@pytest.mark.parametrize(
    'data',
    [
        '',
        '1,2,3',
        '1,2,3,4,5',
        '1,two,3,4',
        'nan,0,0,0',
        'inf,0,0,0',
    ],
)
def test_parse_legacy_action_rejects_invalid_data(data):
    with pytest.raises(ValueError):
        parse_legacy_action(data)


def test_parse_takeoff_accepts_only_bool():
    assert parse_legacy_takeoff(True) is True
    assert parse_legacy_takeoff(False) is False

    with pytest.raises(TypeError):
        parse_legacy_takeoff(1)
