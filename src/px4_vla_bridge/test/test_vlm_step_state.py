import math

import pytest

from px4_vla_bridge.vlm_step_state import (
    HoldSetpoint,
    calculate_step_plan,
    calculate_step_reference,
    capture_hold_setpoint,
    step_completion_condition,
)


@pytest.mark.parametrize(
    'move,expected_x,expected_y',
    [
        ('forward', 11.0, 20.0),
        ('left', 10.0, 19.0),
        ('right', 10.0, 21.0),
    ],
)
def test_step_plan_at_north_heading(
    move,
    expected_x,
    expected_y,
):
    plan = calculate_step_plan(
        suggested_move=move,
        start_x=10.0,
        start_y=20.0,
        start_z=-5.0,
        yaw=0.0,
    )

    assert plan.target_x == pytest.approx(expected_x)
    assert plan.target_y == pytest.approx(expected_y)
    assert plan.target_z == pytest.approx(-5.0)
    assert plan.yaw == pytest.approx(0.0)


@pytest.mark.parametrize(
    'move,expected_x,expected_y',
    [
        ('forward', 10.0, 21.0),
        ('left', 11.0, 20.0),
        ('right', 9.0, 20.0),
    ],
)
def test_step_plan_at_east_heading(
    move,
    expected_x,
    expected_y,
):
    plan = calculate_step_plan(
        suggested_move=move,
        start_x=10.0,
        start_y=20.0,
        start_z=-5.0,
        yaw=math.pi / 2.0,
    )

    assert plan.target_x == pytest.approx(expected_x)
    assert plan.target_y == pytest.approx(expected_y)


@pytest.mark.parametrize(
    'move',
    ['end', 'backward', 'LEFT'],
)
def test_step_plan_rejects_non_movement_commands(move):
    with pytest.raises(ValueError):
        calculate_step_plan(
            suggested_move=move,
            start_x=0.0,
            start_y=0.0,
            start_z=-2.0,
            yaw=0.0,
        )


@pytest.mark.parametrize(
    'field_name,value',
    [
        ('start_x', math.nan),
        ('start_y', math.inf),
        ('start_z', -math.inf),
        ('yaw', math.nan),
        ('distance_m', 0.0),
    ],
)
def test_step_plan_rejects_invalid_values(
    field_name,
    value,
):
    kwargs = {
        'suggested_move': 'forward',
        'start_x': 0.0,
        'start_y': 0.0,
        'start_z': -2.0,
        'yaw': 0.0,
        'distance_m': 1.0,
    }
    kwargs[field_name] = value

    with pytest.raises(ValueError):
        calculate_step_plan(**kwargs)


def test_reference_moves_at_one_metre_per_second():
    plan = calculate_step_plan(
        suggested_move='forward',
        start_x=0.0,
        start_y=0.0,
        start_z=-2.0,
        yaw=0.0,
    )

    reference = calculate_step_reference(
        plan=plan,
        elapsed_sec=0.25,
        speed_m_s=1.0,
    )

    assert reference.x == pytest.approx(0.25)
    assert reference.y == pytest.approx(0.0)
    assert reference.vx == pytest.approx(1.0)
    assert reference.vy == pytest.approx(0.0)
    assert reference.finished is False


def test_reference_stops_at_one_metre_target():
    plan = calculate_step_plan(
        suggested_move='right',
        start_x=0.0,
        start_y=0.0,
        start_z=-2.0,
        yaw=0.0,
    )

    reference = calculate_step_reference(
        plan=plan,
        elapsed_sec=2.0,
        speed_m_s=1.0,
    )

    assert reference.x == pytest.approx(0.0)
    assert reference.y == pytest.approx(1.0)
    assert reference.vx == pytest.approx(0.0)
    assert reference.vy == pytest.approx(0.0)
    assert reference.finished is True


@pytest.mark.parametrize(
    'elapsed_sec,speed_m_s',
    [
        (-0.1, 1.0),
        (0.1, 0.0),
    ],
)
def test_reference_rejects_invalid_time_or_speed(
    elapsed_sec,
    speed_m_s,
):
    plan = calculate_step_plan(
        suggested_move='forward',
        start_x=0.0,
        start_y=0.0,
        start_z=-2.0,
        yaw=0.0,
    )

    with pytest.raises(ValueError):
        calculate_step_reference(
            plan=plan,
            elapsed_sec=elapsed_sec,
            speed_m_s=speed_m_s,
        )


def test_completion_condition_accepts_stable_target():
    plan = calculate_step_plan(
        suggested_move='forward',
        start_x=0.0,
        start_y=0.0,
        start_z=-2.0,
        yaw=0.0,
    )

    assert step_completion_condition(
        current_x=0.95,
        current_y=0.02,
        current_z=-2.03,
        current_vx=0.05,
        current_vy=0.02,
        current_vz=0.01,
        plan=plan,
    )


@pytest.mark.parametrize(
    'current_x,current_vx',
    [
        (0.70, 0.0),
        (1.00, 0.30),
    ],
)
def test_completion_condition_rejects_error_or_motion(
    current_x,
    current_vx,
):
    plan = calculate_step_plan(
        suggested_move='forward',
        start_x=0.0,
        start_y=0.0,
        start_z=-2.0,
        yaw=0.0,
    )

    assert not step_completion_condition(
        current_x=current_x,
        current_y=0.0,
        current_z=-2.0,
        current_vx=current_vx,
        current_vy=0.0,
        current_vz=0.0,
        plan=plan,
    )

def test_capture_hold_setpoint():
    hold = capture_hold_setpoint(
        x=1.25,
        y=-2.5,
        z=-3.0,
        yaw=0.75,
    )

    assert hold == HoldSetpoint(
        x=1.25,
        y=-2.5,
        z=-3.0,
        yaw=0.75,
    )


@pytest.mark.parametrize(
    'field_name,value',
    [
        ('x', math.nan),
        ('y', math.inf),
        ('z', -math.inf),
        ('yaw', 'not-a-number'),
    ],
)
def test_capture_hold_rejects_invalid_values(
    field_name,
    value,
):
    values = {
        'x': 1.0,
        'y': 2.0,
        'z': -3.0,
        'yaw': 0.5,
    }
    values[field_name] = value

    with pytest.raises(ValueError):
        capture_hold_setpoint(**values)
