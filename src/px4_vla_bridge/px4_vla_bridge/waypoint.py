"""Pure-Python helpers for relative forward waypoint control."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class WaypointTarget:
    """Local NED waypoint with a fixed yaw target."""

    x: float
    y: float
    z: float
    yaw: float


@dataclass(frozen=True)
class WaypointSample:
    """Vehicle position and velocity used for arrival detection."""

    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float


def calculate_forward_waypoint(
    *,
    origin_x: float,
    origin_y: float,
    origin_z: float,
    yaw_rad: float,
    forward_distance_m: float,
    takeoff_height_m: float,
    max_horizontal_distance_m: float,
) -> WaypointTarget:
    """Calculate a waypoint forward from the takeoff origin in local NED."""

    values = (
        origin_x,
        origin_y,
        origin_z,
        yaw_rad,
        forward_distance_m,
        takeoff_height_m,
        max_horizontal_distance_m,
    )
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError('Waypoint inputs must all be finite.')

    if forward_distance_m <= 0.0:
        raise ValueError('forward_distance_m must be greater than zero.')

    if takeoff_height_m <= 0.0:
        raise ValueError('takeoff_height_m must be greater than zero.')

    if max_horizontal_distance_m <= 0.0:
        raise ValueError(
            'max_horizontal_distance_m must be greater than zero.'
        )

    if forward_distance_m > max_horizontal_distance_m:
        raise ValueError(
            'Forward waypoint exceeds max_horizontal_distance_m.'
        )

    return WaypointTarget(
        x=float(origin_x + forward_distance_m * math.cos(yaw_rad)),
        y=float(origin_y + forward_distance_m * math.sin(yaw_rad)),
        z=float(origin_z - takeoff_height_m),
        yaw=float(yaw_rad),
    )


def horizontal_distance_m(
    *,
    current_x: float,
    current_y: float,
    target_x: float,
    target_y: float,
) -> float:
    """Return horizontal Euclidean distance in local NED coordinates."""

    return math.hypot(target_x - current_x, target_y - current_y)


def waypoint_arrival_condition(
    *,
    sample: WaypointSample,
    target: WaypointTarget,
    horizontal_tolerance_m: float,
    vertical_tolerance_m: float,
    horizontal_speed_tolerance_mps: float,
    vertical_speed_tolerance_mps: float,
) -> bool:
    """Return whether one sample satisfies all waypoint arrival limits."""

    values = (
        sample.x,
        sample.y,
        sample.z,
        sample.vx,
        sample.vy,
        sample.vz,
        target.x,
        target.y,
        target.z,
        horizontal_tolerance_m,
        vertical_tolerance_m,
        horizontal_speed_tolerance_mps,
        vertical_speed_tolerance_mps,
    )
    if not all(math.isfinite(float(value)) for value in values):
        return False

    if (
        horizontal_tolerance_m <= 0.0
        or vertical_tolerance_m <= 0.0
        or horizontal_speed_tolerance_mps <= 0.0
        or vertical_speed_tolerance_mps <= 0.0
    ):
        raise ValueError('Waypoint arrival tolerances must be positive.')

    horizontal_error = horizontal_distance_m(
        current_x=sample.x,
        current_y=sample.y,
        target_x=target.x,
        target_y=target.y,
    )
    vertical_error = abs(sample.z - target.z)
    horizontal_speed = math.hypot(sample.vx, sample.vy)
    vertical_speed = abs(sample.vz)

    return bool(
        horizontal_error <= horizontal_tolerance_m
        and vertical_error <= vertical_tolerance_m
        and horizontal_speed <= horizontal_speed_tolerance_mps
        and vertical_speed <= vertical_speed_tolerance_mps
    )
