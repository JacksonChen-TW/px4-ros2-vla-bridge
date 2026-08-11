import json
import math

import pytest

from px4_vla_bridge.bridge_schema import (
    BRIDGE_STATUS_OK,
    BRIDGE_STATUS_WRITE_WAYPOINTS_FAIL,
    BRIDGE_STATUS_WRITE_WAYPOINTS_SUCCESS,
    build_flight_control_event,
    build_mission_stop_event,
    build_status_event,
    parse_write_waypoints_command,
)


def test_status_codes():
    assert BRIDGE_STATUS_OK == 500
    assert BRIDGE_STATUS_WRITE_WAYPOINTS_SUCCESS == 501
    assert BRIDGE_STATUS_WRITE_WAYPOINTS_FAIL == 502


def test_build_flight_control_event():
    text = build_flight_control_event(
        latitude=24.7761,
        longitude=121.0415,
        altitude_m=1.25,
        satellites=20,
        voltage_v=15.9,
        current_a=3.2,
        roll_rad=0.1,
        pitch_rad=-0.2,
        yaw_rad=0.6,
        flight_mode='AUTO',
        obstacle_avoidance=False,
    )

    payload = json.loads(text)

    assert payload == {
        'event': 'flight_control',
        'params': {
            'GPS': {
                'lat': 24.7761,
                'lon': 121.0415,
                'alt': 1.25,
                'num_sats': 20,
            },
            'battery': {
                'voltage': 15.9,
                'current': 3.2,
            },
            'att': {
                'roll': 0.1,
                'pitch': -0.2,
                'yaw': 0.6,
            },
            'flight_mode': {
                'mode': 'AUTO',
            },
            'obstacleAvoidance': False,
        },
    }


def test_build_mission_stop_event():
    payload = json.loads(build_mission_stop_event())

    assert payload == {
        'event': 'mission_stop',
    }


def test_build_status_event():
    payload = json.loads(
        build_status_event(
            code=501,
            description='write_waypoints success',
        )
    )

    assert payload == {
        'event': 'status',
        'params': {
            'code': 501,
            'des': 'write_waypoints success',
        },
    }


def test_status_description_is_limited_to_128_characters():
    payload = json.loads(
        build_status_event(
            code=500,
            description='x' * 200,
        )
    )

    assert len(payload['params']['des']) == 128


@pytest.mark.parametrize(
    'field_name,value',
    [
        ('latitude', math.nan),
        ('longitude', math.inf),
        ('altitude_m', -math.inf),
        ('voltage_v', math.nan),
        ('current_a', math.inf),
        ('roll_rad', math.nan),
        ('pitch_rad', math.inf),
        ('yaw_rad', -math.inf),
    ],
)
def test_flight_control_event_rejects_non_finite_values(
    field_name,
    value,
):
    kwargs = {
        'latitude': 24.7761,
        'longitude': 121.0415,
        'altitude_m': 1.0,
        'satellites': 20,
        'voltage_v': 15.9,
        'current_a': 3.2,
        'roll_rad': 0.0,
        'pitch_rad': 0.0,
        'yaw_rad': 0.0,
        'flight_mode': 'AUTO',
        'obstacle_avoidance': False,
    }

    kwargs[field_name] = value

    with pytest.raises(ValueError):
        build_flight_control_event(**kwargs)


def test_parse_write_waypoints_command():
    text = json.dumps(
        {
            'cmd': 'write_waypoints',
            'coordinates': [
                [121.0415, 24.7761],
                [121.0417, 24.7760],
            ],
        }
    )

    waypoints = parse_write_waypoints_command(text)

    assert waypoints == [
        (121.0415, 24.7761),
        (121.0417, 24.7760),
    ]


def test_write_waypoints_rejects_empty_coordinates():
    text = json.dumps(
        {
            'cmd': 'write_waypoints',
            'coordinates': [],
        }
    )

    with pytest.raises(ValueError):
        parse_write_waypoints_command(text)


def test_write_waypoints_rejects_invalid_json():
    with pytest.raises(ValueError):
        parse_write_waypoints_command(
            '{"cmd":"write_waypoints",'
        )


def test_write_waypoints_rejects_wrong_command():
    text = json.dumps(
        {
            'cmd': 'take_off',
            'altitude': 30,
        }
    )

    with pytest.raises(ValueError):
        parse_write_waypoints_command(text)


@pytest.mark.parametrize(
    'coordinate',
    [
        [181.0, 24.7761],
        [-181.0, 24.7761],
        [121.0415, 91.0],
        [121.0415, -91.0],
    ],
)
def test_write_waypoints_rejects_out_of_range_coordinates(
    coordinate,
):
    text = json.dumps(
        {
            'cmd': 'write_waypoints',
            'coordinates': [coordinate],
        }
    )

    with pytest.raises(ValueError):
        parse_write_waypoints_command(text)


@pytest.mark.parametrize(
    'coordinate',
    [
        ['bad', 24.7761],
        [121.0415, 'bad'],
        [121.0415],
        [121.0415, 24.7761, 100.0],
    ],
)
def test_write_waypoints_rejects_invalid_coordinate_shape_or_value(
    coordinate,
):
    text = json.dumps(
        {
            'cmd': 'write_waypoints',
            'coordinates': [coordinate],
        }
    )

    with pytest.raises(ValueError):
        parse_write_waypoints_command(text)

@pytest.mark.parametrize(
    'coordinate',
    [
        [math.nan, 24.7761],
        [math.inf, 24.7761],
        [-math.inf, 24.7761],
        [121.0415, math.nan],
        [121.0415, math.inf],
        [121.0415, -math.inf],
    ],
)
def test_write_waypoints_rejects_non_finite_coordinates(
    coordinate,
):
    text = json.dumps(
        {
            'cmd': 'write_waypoints',
            'coordinates': [coordinate],
        }
    )

    with pytest.raises(ValueError):
        parse_write_waypoints_command(text)
