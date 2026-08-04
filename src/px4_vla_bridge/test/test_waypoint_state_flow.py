from px4_vla_bridge.phase1_bridge import PX4VLAPhase1Bridge
from px4_vla_bridge.phase1_state import Phase1State


class FakeBridge:
    def __init__(self, state):
        self.state = state
        self.armed = True
        self.offboard = True

        self.hover_started_at = 100.0
        self.initial_hover_sec = 2.0
        self.move_timeout_sec = 30.0
        self.hover_at_point_sec = 3.0

        self.target_x = 3.0
        self.target_y = 0.0
        self.setpoint_x = 0.0
        self.setpoint_y = 0.0

        self.waypoint_stable = False
        self.state_age = 0.0

        self.transitions = []
        self.errors = []
        self.offboard_exits = []
        self.capture_count = 0
        self.waypoint_reset_count = 0

        class FakeGate:
            def __init__(inner_self, owner):
                inner_self.owner = owner

            def reset(inner_self):
                inner_self.owner.waypoint_reset_count += 1

        self.waypoint_stability = FakeGate(self)

    def _is_armed(self):
        return self.armed

    def _is_offboard(self):
        return self.offboard

    def _state_age(self, _now):
        return self.state_age

    def _waypoint_is_stable(self):
        return self.waypoint_stable

    def _transition(self, state, reason):
        self.state = state
        self.transitions.append((state, reason))

    def _enter_error(self, reason):
        self.errors.append(reason)
        self.state = Phase1State.ERROR

    def _handle_offboard_exit(self, phase):
        self.offboard_exits.append(phase)

    def _capture_current_horizontal_hold(self):
        self.capture_count += 1


def run_active(bridge, now):
    PX4VLAPhase1Bridge._run_active_state(bridge, now)


def test_initial_hover_transitions_to_move():
    bridge = FakeBridge(Phase1State.HOVER)

    run_active(bridge, now=101.9)
    assert bridge.transitions == []

    run_active(bridge, now=102.0)

    assert bridge.state == Phase1State.MOVE_TO_POINT
    assert bridge.setpoint_x == bridge.target_x
    assert bridge.setpoint_y == bridge.target_y
    assert bridge.waypoint_reset_count == 1


def test_move_remains_active_before_waypoint_is_stable():
    bridge = FakeBridge(Phase1State.MOVE_TO_POINT)
    bridge.waypoint_stable = False
    bridge.state_age = 10.0

    run_active(bridge, now=110.0)

    assert bridge.state == Phase1State.MOVE_TO_POINT
    assert bridge.transitions == []
    assert bridge.errors == []


def test_move_transitions_to_waypoint_hover_when_stable():
    bridge = FakeBridge(Phase1State.MOVE_TO_POINT)
    bridge.waypoint_stable = True
    bridge.state_age = 5.0

    run_active(bridge, now=120.0)

    assert bridge.state == Phase1State.HOVER_AT_POINT
    assert bridge.hover_started_at == 120.0


def test_move_timeout_captures_current_hold_and_enters_error():
    bridge = FakeBridge(Phase1State.MOVE_TO_POINT)
    bridge.state_age = 30.1

    run_active(bridge, now=130.1)

    assert bridge.capture_count == 1
    assert bridge.state == Phase1State.ERROR
    assert bridge.errors == [
        'Forward waypoint was not reached within the timeout.'
    ]


def test_waypoint_hover_transitions_to_landing():
    bridge = FakeBridge(Phase1State.HOVER_AT_POINT)
    bridge.hover_started_at = 200.0

    run_active(bridge, now=202.9)
    assert bridge.transitions == []

    run_active(bridge, now=203.0)

    assert bridge.state == Phase1State.LANDING


def test_move_offboard_exit_uses_existing_safety_handler():
    bridge = FakeBridge(Phase1State.MOVE_TO_POINT)
    bridge.offboard = False

    run_active(bridge, now=100.0)

    assert bridge.offboard_exits == ['move to point']


def test_waypoint_hover_offboard_exit_uses_existing_safety_handler():
    bridge = FakeBridge(Phase1State.HOVER_AT_POINT)
    bridge.offboard = False

    run_active(bridge, now=100.0)

    assert bridge.offboard_exits == ['waypoint hover']


def test_capture_current_horizontal_hold_uses_current_position():
    from types import SimpleNamespace

    bridge = SimpleNamespace(
        local_position=SimpleNamespace(x=1.25, y=-2.50),
        setpoint_x=3.0,
        setpoint_y=0.0,
    )

    PX4VLAPhase1Bridge._capture_current_horizontal_hold(bridge)

    assert bridge.setpoint_x == 1.25
    assert bridge.setpoint_y == -2.50


def test_capture_current_horizontal_hold_ignores_non_finite_position():
    from types import SimpleNamespace

    bridge = SimpleNamespace(
        local_position=SimpleNamespace(x=float('nan'), y=1.0),
        setpoint_x=3.0,
        setpoint_y=0.0,
    )

    PX4VLAPhase1Bridge._capture_current_horizontal_hold(bridge)

    assert bridge.setpoint_x == 3.0
    assert bridge.setpoint_y == 0.0
