"""JSON schemas for the new Bridge_MAVLink ROS interface."""

from __future__ import annotations

import json
import math


BRIDGE_STATUS_OK = 500
BRIDGE_STATUS_WRITE_WAYPOINTS_SUCCESS = 501
BRIDGE_STATUS_WRITE_WAYPOINTS_FAIL = 502


def _require_finite(value: float, name: str) -> float:
    value = float(value)

    if not math.isfinite(value):
        raise ValueError(f'{name} must be finite.')

    return value


def build_flight_control_event(
    *,
    latitude: float,
    longitude: float,
    altitude_m: float,
    satellites: int,
    voltage_v: float,
    current_a: float,
    roll_rad: float,
    pitch_rad: float,
    yaw_rad: float,
    flight_mode: str,
    obstacle_avoidance: bool = False,
) -> str:
    """Build the new /bridge_event flight_control JSON payload."""

    payload = {
        'event': 'flight_control',
        'params': {
            'GPS': {
                'lat': _require_finite(latitude, 'latitude'),
                'lon': _require_finite(longitude, 'longitude'),
                'alt': _require_finite(altitude_m, 'altitude_m'),
                'num_sats': int(satellites),
            },
            'battery': {
                'voltage': _require_finite(voltage_v, 'voltage_v'),
                'current': _require_finite(current_a, 'current_a'),
            },
            'att': {
                'roll': _require_finite(roll_rad, 'roll_rad'),
                'pitch': _require_finite(pitch_rad, 'pitch_rad'),
                'yaw': _require_finite(yaw_rad, 'yaw_rad'),
            },
            'flight_mode': {
                'mode': str(flight_mode),
            },
            'obstacleAvoidance': bool(obstacle_avoidance),
        },
    }

    return json.dumps(
        payload,
        ensure_ascii=False,
        separators=(',', ':'),
        allow_nan=False,
    )


def build_mission_stop_event() -> str:
    """Build the new /bridge_event mission_stop payload."""

    return json.dumps(
        {
            'event': 'mission_stop',
        },
        ensure_ascii=False,
        separators=(',', ':'),
        allow_nan=False,
    )


def build_status_event(
    *,
    code: int,
    description: str,
) -> str:
    """Build the new /bridge_event status payload."""

    payload = {
        'event': 'status',
        'params': {
            'code': int(code),
            'des': str(description)[:128],
        },
    }

    return json.dumps(
        payload,
        ensure_ascii=False,
        separators=(',', ':'),
        allow_nan=False,
    )


def parse_bridge_command(data: str) -> dict:
    """Parse and validate a /bridge_cmd JSON object.

    This function only parses data. It never controls PX4.
    """

    try:
        payload = json.loads(data)
    except (TypeError, ValueError, json.JSONDecodeError) as exc:
        raise ValueError('bridge_cmd must contain valid JSON.') from exc

    if not isinstance(payload, dict):
        raise ValueError('bridge_cmd JSON must be an object.')

    command = payload.get('cmd')

    if not isinstance(command, str) or not command:
        raise ValueError('bridge_cmd requires a non-empty cmd string.')

    return payload


def parse_write_waypoints_command(
    data: str,
) -> list[tuple[float, float]]:
    """Parse write_waypoints coordinates in [longitude, latitude] order."""

    payload = parse_bridge_command(data)

    if payload['cmd'] != 'write_waypoints':
        raise ValueError(
            'Expected cmd="write_waypoints".'
        )

    coordinates = payload.get('coordinates')

    if not isinstance(coordinates, list) or not coordinates:
        raise ValueError(
            'write_waypoints requires a non-empty coordinates list.'
        )

    waypoints = []

    for index, coordinate in enumerate(coordinates):
        if (
            not isinstance(coordinate, (list, tuple))
            or len(coordinate) != 2
        ):
            raise ValueError(
                f'Waypoint {index} must be [longitude, latitude].'
            )

        try:
            longitude = float(coordinate[0])
            latitude = float(coordinate[1])
        except (TypeError, ValueError) as exc:
            raise ValueError(
                f'Waypoint {index} coordinates must be numeric.'
            ) from exc

        if not (
            math.isfinite(longitude)
            and math.isfinite(latitude)
        ):
            raise ValueError(
                f'Waypoint {index} coordinates must be finite.'
            )

        if not -180.0 <= longitude <= 180.0:
            raise ValueError(
                f'Waypoint {index} longitude is out of range.'
            )

        if not -90.0 <= latitude <= 90.0:
            raise ValueError(
                f'Waypoint {index} latitude is out of range.'
            )

        waypoints.append(
            (longitude, latitude)
        )

    return waypoints


BRIDGE_FLIGHT_MODES = {
    'AUTO',
    'GUIDED',
    'LOITER',
    'RTL',
    'LAND',
}


def parse_set_flight_mode_command(data: str) -> str:
    """Parse and validate a set_flight_mode bridge command."""

    payload = parse_bridge_command(data)

    if payload['cmd'] != 'set_flight_mode':
        raise ValueError(
            'Expected cmd="set_flight_mode".'
        )

    mode = payload.get('mode')

    if not isinstance(mode, str) or not mode:
        raise ValueError(
            'set_flight_mode requires a non-empty mode string.'
        )

    if mode not in BRIDGE_FLIGHT_MODES:
        raise ValueError(
            f'Unsupported flight mode: {mode}.'
        )

    return mode


def parse_mission_abort_command(data: str) -> None:
    """Parse and validate a mission_abort bridge command."""

    payload = parse_bridge_command(data)

    if payload['cmd'] != 'mission_abort':
        raise ValueError(
            'Expected cmd="mission_abort".'
        )

    return None


def parse_arm_command(data: str) -> None:
    """Parse and validate an arm bridge command."""

    payload = parse_bridge_command(data)

    if payload['cmd'] != 'arm':
        raise ValueError(
            'Expected cmd="arm".'
        )

    return None


def parse_disarm_command(data: str) -> None:
    """Parse and validate a disarm bridge command."""

    payload = parse_bridge_command(data)

    if payload['cmd'] != 'disarm':
        raise ValueError(
            'Expected cmd="disarm".'
        )

    return None


def parse_take_off_command(data: str) -> float:
    """Parse and validate a take_off bridge command."""

    payload = parse_bridge_command(data)

    if payload['cmd'] != 'take_off':
        raise ValueError(
            'Expected cmd="take_off".'
        )

    altitude = payload.get('altitude')

    try:
        altitude_m = float(altitude)
    except (TypeError, ValueError) as exc:
        raise ValueError(
            'take_off altitude must be numeric.'
        ) from exc

    if not math.isfinite(altitude_m):
        raise ValueError(
            'take_off altitude must be finite.'
        )

    if altitude_m <= 0.0:
        raise ValueError(
            'take_off altitude must be greater than zero.'
        )

    return altitude_m

DECISION_RESULTS = {
    'GO',
    'STOP',
}


def parse_decision_result(data: str) -> str:
    """Parse and validate a depth-detection decision result."""

    if not isinstance(data, str):
        raise ValueError(
            'decision result must be a string.'
        )

    decision = data.strip()

    if decision not in DECISION_RESULTS:
        raise ValueError(
            'decision result must be "GO" or "STOP".'
        )

    return decision


def parse_vlm_result(
    data: str,
) -> tuple[float, float, float, float]:
    """Parse and validate a VLM relative-motion result."""

    try:
        payload = json.loads(data)
    except (TypeError, ValueError, json.JSONDecodeError) as exc:
        raise ValueError(
            'vlm result must contain valid JSON.'
        ) from exc

    if not isinstance(payload, dict):
        raise ValueError(
            'vlm result JSON must be an object.'
        )

    values = []

    for name in ('dx', 'dy', 'dz', 'dyaw'):
        if name not in payload:
            raise ValueError(
                f'vlm result requires {name}.'
            )

        value = payload[name]

        if isinstance(value, bool):
            raise ValueError(
                f'vlm result {name} must be numeric.'
            )

        try:
            number = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(
                f'vlm result {name} must be numeric.'
            ) from exc

        if not math.isfinite(number):
            raise ValueError(
                f'vlm result {name} must be finite.'
            )

        values.append(number)

    return tuple(values)

