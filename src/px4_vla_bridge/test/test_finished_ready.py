from types import SimpleNamespace

import pytest

from px4_vla_bridge.phase1_bridge import PX4VLAPhase1Bridge
from px4_vla_bridge.phase1_state import Phase1State, StabilityGate


class FakeBridge:
    def __init__(
        self,
        *,
        required_cycles=3,
        telemetry_stale=False,
        telemetry_ready=True,
        land_stale=False,
        failsafe=False,
        armed=False,
        landed=True,
        at_rest=True,
        offboard=False,
    ):
        self.finished_ready_stability = StabilityGate(required_cycles)
        self.vehicle_status = SimpleNamespace(failsafe=failsafe)

        self._telemetry_stale_value = telemetry_stale
        self._telemetry_ready_value = telemetry_ready
        self._land_stale_value = land_stale
        self._armed_value = armed
        self._landed_value = landed
        self._at_rest_value = at_rest
        self._offboard_value = offboard

        self.clear_count = 0
        self.transitions = []

    def _telemetry_stale(self, _now):
        return self._telemetry_stale_value

    def _telemetry_ready(self):
        return self._telemetry_ready_value

    def _land_telemetry_stale(self, _now):
        return self._land_stale_value

    def _is_armed(self):
        return self._armed_value

    def _is_landed(self):
        return self._landed_value

    def _is_at_rest(self):
        return self._at_rest_value

    def _is_offboard(self):
        return self._offboard_value

    def _clear_flight_plan(self):
        self.clear_count += 1
        self.finished_ready_stability.reset()

    def _transition(self, state, reason):
        self.transitions.append((state, reason))


def run_finished(bridge, now=100.0):
    PX4VLAPhase1Bridge._run_finished(bridge, now)


def test_finished_transitions_to_ready_after_consecutive_safe_cycles():
    bridge = FakeBridge(required_cycles=3)

    run_finished(bridge)
    run_finished(bridge)

    assert bridge.transitions == []
    assert bridge.clear_count == 0

    run_finished(bridge)

    assert bridge.clear_count == 1
    assert bridge.transitions[-1][0] == Phase1State.READY


def test_finished_safety_interruption_resets_stability_counter():
    bridge = FakeBridge(required_cycles=3)

    run_finished(bridge)
    run_finished(bridge)

    bridge._landed_value = False
    run_finished(bridge)

    bridge._landed_value = True
    run_finished(bridge)
    run_finished(bridge)

    assert bridge.transitions == []

    run_finished(bridge)

    assert bridge.transitions[-1][0] == Phase1State.READY


def test_finished_enters_resetting_hold_when_still_offboard():
    bridge = FakeBridge(required_cycles=1, offboard=True)

    run_finished(bridge)

    assert bridge.clear_count == 1
    assert bridge.transitions[-1][0] == Phase1State.RESETTING_HOLD


@pytest.mark.parametrize(
    "override",
    [
        {"telemetry_stale": True},
        {"telemetry_ready": False},
        {"land_stale": True},
        {"failsafe": True},
        {"armed": True},
        {"landed": False},
        {"at_rest": False},
    ],
)
def test_finished_does_not_leave_when_safety_condition_fails(override):
    bridge = FakeBridge(required_cycles=1, **override)

    run_finished(bridge)

    assert bridge.clear_count == 0
    assert bridge.transitions == []
