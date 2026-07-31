from px4_vla_bridge.phase1_state import Phase1State, StabilityGate


def test_state_values_are_stable_strings():
    assert Phase1State.HOVER.value == 'HOVER'
    assert Phase1State.ERROR.value == 'ERROR'


def test_stability_gate_requires_consecutive_cycles():
    gate = StabilityGate(required_cycles=3)

    assert gate.update(True) is False
    assert gate.update(True) is False
    assert gate.update(False) is False
    assert gate.update(True) is False
    assert gate.update(True) is False
    assert gate.update(True) is True


def test_stability_gate_reset():
    gate = StabilityGate(required_cycles=2)

    assert gate.update(True) is False
    gate.reset()
    assert gate.update(True) is False
    assert gate.update(True) is True
