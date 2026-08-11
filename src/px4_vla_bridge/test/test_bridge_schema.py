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
    parse_arm_command,
    parse_disarm_command,
    parse_mission_abort_command,
    parse_set_flight_mode_command,
    parse_take_off_command,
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



@pytest.mark.parametrize(
    'mode',
    [
        'AUTO',
        'GUIDED',
        'LOITER',
        'RTL',
        'LAND',
    ],
)
def test_parse_set_flight_mode_command(mode):
    text = json.dumps(
        {
            'cmd': 'set_flight_mode',
            'mode': mode,
        }
    )

    assert parse_set_flight_mode_command(text) == mode


@pytest.mark.parametrize(
    'mode',
    [
        '',
        'auto',
        'OFFBOARD',
        'MANUAL',
        123,
        None,
    ],
)
def test_set_flight_mode_rejects_invalid_mode(mode):
    text = json.dumps(
        {
            'cmd': 'set_flight_mode',
            'mode': mode,
        }
    )

    with pytest.raises(ValueError):
        parse_set_flight_mode_command(text)


def test_set_flight_mode_rejects_wrong_command():
    text = json.dumps(
        {
            'cmd': 'take_off',
            'mode': 'AUTO',
        }
    )

    with pytest.raises(ValueError):
        parse_set_flight_mode_command(text)



def test_parse_mission_abort_command():
    text = json.dumps(
        {
            'cmd': 'mission_abort',
        }
    )

    assert parse_mission_abort_command(text) is None


def test_mission_abort_rejects_wrong_command():
    text = json.dumps(
        {
            'cmd': 'arm',
        }
    )

    with pytest.raises(ValueError):
        parse_mission_abort_command(text)



def test_parse_arm_command():
    text = json.dumps(
        {
            'cmd': 'arm',
        }
    )

    assert parse_arm_command(text) is None


def test_arm_rejects_wrong_command():
    text = json.dumps(
        {
            'cmd': 'disarm',
        }
    )

    with pytest.raises(ValueError):
        parse_arm_command(text)


def test_parse_disarm_command():
    text = json.dumps(
        {
            'cmd': 'disarm',
        }
    )

    assert parse_disarm_command(text) is None


def test_disarm_rejects_wrong_command():
    text = json.dumps(
        {
            'cmd': 'arm',
        }
    )

    with pytest.raises(ValueError):
        parse_disarm_command(text)



def test_parse_take_off_command():
    text = json.dumps(
        {
            'cmd': 'take_off',
            'altitude': 30,
        }
    )

    assert parse_take_off_command(text) == 30.0


@pytest.mark.parametrize(
    'altitude',
    [
        0,
        -1,
        -10.5,
        'bad',
        None,
        math.nan,
        math.inf,
        -math.inf,
    ],
)
def test_take_off_rejects_invalid_altitude(altitude):
    text = json.dumps(
        {
            'cmd': 'take_off',
            'altitude': altitude,
        }
    )

    with pytest.raises(ValueError):
        parse_take_off_command(text)


def test_take_off_rejects_wrong_command():
    text = json.dumps(
        {
            'cmd': 'arm',
            'altitude': 30,
        }
    )

    with pytest.raises(ValueError):
        parse_take_off_command(text)
