import math

import pytest

from px4_vla_bridge.waypoint import (
    WaypointSample,
    WaypointTarget,
    calculate_forward_waypoint,
    horizontal_distance_m,
    waypoint_arrival_condition,
)


@pytest.mark.parametrize(
    ('yaw_rad', 'expected_x', 'expected_y'),
    [
        (0.0, 13.0, 20.0),
        (math.pi / 2.0, 10.0, 23.0),
        (math.pi, 7.0, 20.0),
        (-math.pi / 2.0, 10.0, 17.0),
    ],
)
def test_calculate_forward_waypoint_uses_heading(
    yaw_rad,
    expected_x,
    expected_y,
):
    target = calculate_forward_waypoint(
        origin_x=10.0,
        origin_y=20.0,
        origin_z=-2.0,
        yaw_rad=yaw_rad,
        forward_distance_m=3.0,
        takeoff_height_m=3.0,
        max_horizontal_distance_m=5.0,
    )

    assert target.x == pytest.approx(expected_x)
    assert target.y == pytest.approx(expected_y)
    assert target.z == pytest.approx(-5.0)
    assert target.yaw == pytest.approx(yaw_rad)


def test_waypoint_rejects_distance_over_limit():
    with pytest.raises(
        ValueError,
        match='exceeds max_horizontal_distance_m',
    ):
        calculate_forward_waypoint(
            origin_x=0.0,
            origin_y=0.0,
            origin_z=0.0,
            yaw_rad=0.0,
            forward_distance_m=6.0,
            takeoff_height_m=3.0,
            max_horizontal_distance_m=5.0,
        )


@pytest.mark.parametrize(
    'invalid_distance',
    [0.0, -1.0],
)
def test_waypoint_rejects_non_positive_forward_distance(
    invalid_distance,
):
    with pytest.raises(
        ValueError,
        match='forward_distance_m must be greater than zero',
    ):
        calculate_forward_waypoint(
            origin_x=0.0,
            origin_y=0.0,
            origin_z=0.0,
            yaw_rad=0.0,
            forward_distance_m=invalid_distance,
            takeoff_height_m=3.0,
            max_horizontal_distance_m=5.0,
        )


def test_horizontal_distance():
    distance = horizontal_distance_m(
        current_x=1.0,
        current_y=2.0,
        target_x=4.0,
        target_y=6.0,
    )

    assert distance == pytest.approx(5.0)


def test_waypoint_arrival_condition_accepts_stable_sample():
    target = WaypointTarget(x=3.0, y=0.0, z=-3.0, yaw=0.0)
    sample = WaypointSample(
        x=2.85,
        y=0.05,
        z=-2.90,
        vx=0.10,
        vy=0.10,
        vz=0.05,
    )

    assert waypoint_arrival_condition(
        sample=sample,
        target=target,
        horizontal_tolerance_m=0.30,
        vertical_tolerance_m=0.30,
        horizontal_speed_tolerance_mps=0.40,
        vertical_speed_tolerance_mps=0.30,
    )


@pytest.mark.parametrize(
    'sample',
    [
        WaypointSample(
            x=2.0, y=0.0, z=-3.0,
            vx=0.0, vy=0.0, vz=0.0,
        ),
        WaypointSample(
            x=3.0, y=0.0, z=-2.0,
            vx=0.0, vy=0.0, vz=0.0,
        ),
        WaypointSample(
            x=3.0, y=0.0, z=-3.0,
            vx=0.5, vy=0.0, vz=0.0,
        ),
        WaypointSample(
            x=3.0, y=0.0, z=-3.0,
            vx=0.0, vy=0.0, vz=0.4,
        ),
    ],
)
def test_waypoint_arrival_condition_rejects_unstable_sample(sample):
    target = WaypointTarget(x=3.0, y=0.0, z=-3.0, yaw=0.0)

    assert not waypoint_arrival_condition(
        sample=sample,
        target=target,
        horizontal_tolerance_m=0.30,
        vertical_tolerance_m=0.30,
        horizontal_speed_tolerance_mps=0.40,
        vertical_speed_tolerance_mps=0.30,
    )


def test_waypoint_arrival_rejects_non_finite_sample():
    target = WaypointTarget(x=3.0, y=0.0, z=-3.0, yaw=0.0)
    sample = WaypointSample(
        x=float('nan'),
        y=0.0,
        z=-3.0,
        vx=0.0,
        vy=0.0,
        vz=0.0,
    )

    assert not waypoint_arrival_condition(
        sample=sample,
        target=target,
        horizontal_tolerance_m=0.30,
        vertical_tolerance_m=0.30,
        horizontal_speed_tolerance_mps=0.40,
        vertical_speed_tolerance_mps=0.30,
    )
