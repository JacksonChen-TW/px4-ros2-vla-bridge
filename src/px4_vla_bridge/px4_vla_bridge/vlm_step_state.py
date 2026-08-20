"""Pure motion logic for VLM single-step PX4 control."""

from __future__ import annotations

from dataclasses import dataclass
import math


MOVEMENT_COMMANDS = (
    'forward',
    'left',
    'right',
)


@dataclass(frozen=True)
class HoldSetpoint:
    """Fixed local NED position used while waiting for VLM."""

    x: float
    y: float
    z: float
    yaw: float


@dataclass(frozen=True)
class StepPlan:
    """One body-relative movement converted to local NED."""

    suggested_move: str
    start_x: float
    start_y: float
    start_z: float
    target_x: float
    target_y: float
    target_z: float
    yaw: float
    unit_x: float
    unit_y: float
    distance_m: float


@dataclass(frozen=True)
class StepReference:
    """Time-based position and velocity reference for one step."""

    x: float
    y: float
    z: float
    vx: float
    vy: float
    vz: float
    yaw: float
    progress_m: float
    finished: bool


def _require_finite(name: str, value: float) -> float:
    try:
        converted = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(
            f'{name} must be numeric.'
        ) from exc

    if not math.isfinite(converted):
        raise ValueError(
            f'{name} must be finite.'
        )

    return converted


def capture_hold_setpoint(
    *,
    x: float,
    y: float,
    z: float,
    yaw: float,
) -> HoldSetpoint:
    """Validate and capture one fixed local NED hold target."""

    return HoldSetpoint(
        x=_require_finite('x', x),
        y=_require_finite('y', y),
        z=_require_finite('z', z),
        yaw=_require_finite('yaw', yaw),
    )


def calculate_step_plan(
    *,
    suggested_move: str,
    start_x: float,
    start_y: float,
    start_z: float,
    yaw: float,
    distance_m: float = 1.0,
) -> StepPlan:
    """Convert one body-relative movement into a local NED target."""

    if suggested_move not in MOVEMENT_COMMANDS:
        raise ValueError(
            'suggested_move must be forward, left, or right.'
        )

    valid_x = _require_finite('start_x', start_x)
    valid_y = _require_finite('start_y', start_y)
    valid_z = _require_finite('start_z', start_z)
    valid_yaw = _require_finite('yaw', yaw)
    valid_distance = _require_finite(
        'distance_m',
        distance_m,
    )

    if valid_distance <= 0.0:
        raise ValueError(
            'distance_m must be greater than zero.'
        )

    cosine = math.cos(valid_yaw)
    sine = math.sin(valid_yaw)

    if suggested_move == 'forward':
        unit_x = cosine
        unit_y = sine
    elif suggested_move == 'right':
        unit_x = -sine
        unit_y = cosine
    else:
        unit_x = sine
        unit_y = -cosine

    return StepPlan(
        suggested_move=suggested_move,
        start_x=valid_x,
        start_y=valid_y,
        start_z=valid_z,
        target_x=valid_x + unit_x * valid_distance,
        target_y=valid_y + unit_y * valid_distance,
        target_z=valid_z,
        yaw=valid_yaw,
        unit_x=unit_x,
        unit_y=unit_y,
        distance_m=valid_distance,
    )


def calculate_step_reference(
    *,
    plan: StepPlan,
    elapsed_sec: float,
    speed_m_s: float = 1.0,
) -> StepReference:
    """Calculate the moving reference along a step plan."""

    valid_elapsed = _require_finite(
        'elapsed_sec',
        elapsed_sec,
    )
    valid_speed = _require_finite(
        'speed_m_s',
        speed_m_s,
    )

    if valid_elapsed < 0.0:
        raise ValueError(
            'elapsed_sec must not be negative.'
        )

    if valid_speed <= 0.0:
        raise ValueError(
            'speed_m_s must be greater than zero.'
        )

    progress = min(
        plan.distance_m,
        valid_elapsed * valid_speed,
    )
    finished = progress >= plan.distance_m

    velocity = 0.0 if finished else valid_speed

    return StepReference(
        x=plan.start_x + plan.unit_x * progress,
        y=plan.start_y + plan.unit_y * progress,
        z=plan.start_z,
        vx=plan.unit_x * velocity,
        vy=plan.unit_y * velocity,
        vz=0.0,
        yaw=plan.yaw,
        progress_m=progress,
        finished=finished,
    )


def step_completion_condition(
    *,
    current_x: float,
    current_y: float,
    current_z: float,
    current_vx: float,
    current_vy: float,
    current_vz: float,
    plan: StepPlan,
    position_tolerance_m: float = 0.15,
    vertical_tolerance_m: float = 0.15,
    velocity_tolerance_m_s: float = 0.15,
) -> bool:
    """Return whether the vehicle is stably at the step target."""

    values = (
        current_x,
        current_y,
        current_z,
        current_vx,
        current_vy,
        current_vz,
    )

    try:
        converted = tuple(float(value) for value in values)
    except (TypeError, ValueError):
        return False

    if not all(math.isfinite(value) for value in converted):
        return False

    (
        valid_x,
        valid_y,
        valid_z,
        valid_vx,
        valid_vy,
        valid_vz,
    ) = converted

    horizontal_error = math.hypot(
        plan.target_x - valid_x,
        plan.target_y - valid_y,
    )
    vertical_error = abs(plan.target_z - valid_z)
    horizontal_speed = math.hypot(valid_vx, valid_vy)
    vertical_speed = abs(valid_vz)

    return (
        horizontal_error <= position_tolerance_m
        and vertical_error <= vertical_tolerance_m
        and horizontal_speed <= velocity_tolerance_m_s
        and vertical_speed <= velocity_tolerance_m_s
    )
