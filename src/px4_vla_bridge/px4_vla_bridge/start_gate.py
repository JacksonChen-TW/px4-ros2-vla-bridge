"""Pure start-gate evaluation for the Phase 1 bridge."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class StartGateInput:
    """Values that the bridge itself requires before starting a task."""

    failsafe: bool
    landed: bool
    xy_valid: bool
    z_valid: bool
    x: float
    y: float
    z: float
    heading: float


def evaluate_start_gate(data: StartGateInput) -> Optional[str]:
    """Return a rejection reason, or None when bridge inputs are usable."""

    if data.failsafe:
        return 'PX4 failsafe is active.'

    if not data.landed:
        return 'PX4 does not report the vehicle as landed.'

    if not data.xy_valid:
        return 'PX4 horizontal position is invalid.'

    if not data.z_valid:
        return 'PX4 vertical position is invalid.'

    setpoint_inputs = (
        data.x,
        data.y,
        data.z,
        data.heading,
    )
    if not all(math.isfinite(float(value)) for value in setpoint_inputs):
        return 'PX4 start position or heading contains invalid data.'

    return None
