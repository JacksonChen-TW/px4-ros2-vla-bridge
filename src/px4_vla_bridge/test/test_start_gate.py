import math

import pytest

from px4_vla_bridge.start_gate import (
    StartGateInput,
    evaluate_start_gate,
)


def valid_input(**overrides):
    values = {
        'failsafe': False,
        'landed': True,
        'xy_valid': True,
        'z_valid': True,
        'x': 1.0,
        'y': 2.0,
        'z': -0.2,
        'heading': 0.5,
    }
    values.update(overrides)
    return StartGateInput(**values)


def test_valid_start_gate_input_passes():
    assert evaluate_start_gate(valid_input()) is None


def test_failsafe_is_rejected():
    assert evaluate_start_gate(
        valid_input(failsafe=True)
    ) == 'PX4 failsafe is active.'


def test_not_landed_is_rejected():
    assert evaluate_start_gate(
        valid_input(landed=False)
    ) == 'PX4 does not report the vehicle as landed.'


@pytest.mark.parametrize(
    ('field', 'expected'),
    [
        ('xy_valid', 'PX4 horizontal position is invalid.'),
        ('z_valid', 'PX4 vertical position is invalid.'),
    ],
)
def test_invalid_local_position_flags_are_rejected(field, expected):
    assert evaluate_start_gate(
        valid_input(**{field: False})
    ) == expected


@pytest.mark.parametrize('field', ['x', 'y', 'z', 'heading'])
@pytest.mark.parametrize(
    'invalid_value',
    [math.nan, math.inf, -math.inf],
)
def test_non_finite_setpoint_inputs_are_rejected(
    field,
    invalid_value,
):
    result = evaluate_start_gate(
        valid_input(**{field: invalid_value})
    )
    assert result == (
        'PX4 start position or heading contains invalid data.'
    )
