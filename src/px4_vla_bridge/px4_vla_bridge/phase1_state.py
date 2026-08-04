"""Pure-Python helpers for the Phase 1 state machine."""

from enum import Enum


class Phase1State(str, Enum):
    """States used by the minimum PX4 Offboard takeoff/hover/land flow."""

    WAITING_PX4 = 'WAITING_PX4'
    READY = 'READY'
    RESETTING_HOLD = 'RESETTING_HOLD'
    PRESTREAM = 'PRESTREAM'
    REQUEST_OFFBOARD = 'REQUEST_OFFBOARD'
    REQUEST_ARM = 'REQUEST_ARM'
    ARMED_TEST = 'ARMED_TEST'
    REQUEST_HOLD_DISARM = 'REQUEST_HOLD_DISARM'
    REQUEST_DISARM = 'REQUEST_DISARM'
    TAKEOFF = 'TAKEOFF'
    HOVER = 'HOVER'
    MOVE_TO_POINT = 'MOVE_TO_POINT'
    HOVER_AT_POINT = 'HOVER_AT_POINT'
    MANUAL_TAKEOVER = 'MANUAL_TAKEOVER'
    LANDING = 'LANDING'
    FINISHED = 'FINISHED'
    ERROR = 'ERROR'


class StabilityGate:
    """Require a condition to remain true for a fixed number of cycles."""

    def __init__(self, required_cycles: int) -> None:
        if required_cycles < 1:
            raise ValueError('required_cycles must be at least 1')
        self.required_cycles = required_cycles
        self.current_cycles = 0

    def reset(self) -> None:
        """Clear the accumulated stable-cycle count."""
        self.current_cycles = 0

    def update(self, condition: bool) -> bool:
        """Return True once the condition is stable for the required cycles."""
        if condition:
            self.current_cycles += 1
        else:
            self.current_cycles = 0
        return self.current_cycles >= self.required_cycles
