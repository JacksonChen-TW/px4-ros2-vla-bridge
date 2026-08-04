"""Tests for pure legacy command state handling."""

import pytest

from px4_vla_bridge.legacy_command import LegacyCommandState


def test_accept_action_preserves_legacy_semantics():
    state = LegacyCommandState()

    command = state.accept_action(
        '1.5,-2.0,0.25,10',
        now_sec=100.0,
    )

    assert command.north_intent == pytest.approx(1.5)
    assert command.east_intent == pytest.approx(-2.0)
    assert command.vertical_intent == pytest.approx(0.25)
    assert command.heading_delta_deg == pytest.approx(10.0)
    assert command.received_at_sec == pytest.approx(100.0)
    assert state.last_action is command


def test_invalid_action_does_not_replace_last_valid_action():
    state = LegacyCommandState()
    original = state.accept_action('1,2,3,4', now_sec=10.0)

    with pytest.raises(ValueError):
        state.accept_action('invalid', now_sec=11.0)

    assert state.last_action is original


def test_takeoff_true_and_false_only_update_request_state():
    state = LegacyCommandState()

    assert state.accept_takeoff(True, now_sec=20.0) is True
    assert state.takeoff_requested is True
    assert state.last_takeoff_update_sec == pytest.approx(20.0)

    assert state.accept_takeoff(False, now_sec=21.0) is False
    assert state.takeoff_requested is False
    assert state.last_takeoff_update_sec == pytest.approx(21.0)


def test_action_freshness_uses_120_second_default_timeout():
    state = LegacyCommandState()
    state.accept_action('0,0,0,0', now_sec=100.0)

    assert state.action_is_fresh(220.0) is True
    assert state.action_is_fresh(220.001) is False


def test_action_is_not_fresh_before_first_valid_command():
    state = LegacyCommandState()

    assert state.action_age_sec(100.0) is None
    assert state.action_is_fresh(100.0) is False


def test_future_received_time_is_not_treated_as_fresh():
    state = LegacyCommandState()
    state.accept_action('0,0,0,0', now_sec=100.0)

    assert state.action_age_sec(99.0) is None
    assert state.action_is_fresh(99.0) is False


@pytest.mark.parametrize(
    'timeout',
    [0.0, -1.0, float('nan'), float('inf')],
)
def test_rejects_invalid_timeout(timeout):
    with pytest.raises(ValueError):
        LegacyCommandState(action_timeout_sec=timeout)


@pytest.mark.parametrize(
    'now_sec',
    [-1.0, float('nan'), float('inf')],
)
def test_rejects_invalid_receive_time(now_sec):
    state = LegacyCommandState()

    with pytest.raises(ValueError):
        state.accept_action('0,0,0,0', now_sec=now_sec)

    with pytest.raises(ValueError):
        state.accept_takeoff(True, now_sec=now_sec)
