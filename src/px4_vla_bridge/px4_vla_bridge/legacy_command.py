"""Pure-Python state handling for legacy VLA commands."""

from dataclasses import dataclass
import math
from typing import Optional

from px4_vla_bridge.legacy_schema import (
    parse_legacy_action,
    parse_legacy_takeoff,
)


@dataclass(frozen=True)
class LegacyActionCommand:
    """One validated legacy action command."""

    north_intent: float
    east_intent: float
    vertical_intent: float
    heading_delta_deg: float
    received_at_sec: float


class LegacyCommandState:
    """Store validated legacy command state without controlling PX4."""

    DEFAULT_ACTION_TIMEOUT_SEC = 120.0

    def __init__(
        self,
        action_timeout_sec: float = DEFAULT_ACTION_TIMEOUT_SEC,
    ) -> None:
        if (
            not math.isfinite(action_timeout_sec)
            or action_timeout_sec <= 0.0
        ):
            raise ValueError(
                'action_timeout_sec must be finite and greater than zero.'
            )

        self.action_timeout_sec = float(action_timeout_sec)
        self.last_action: Optional[LegacyActionCommand] = None
        self.takeoff_requested = False
        self.last_takeoff_update_sec: Optional[float] = None

    @staticmethod
    def _validate_time(now_sec: float) -> float:
        value = float(now_sec)
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(
                'Command receive time must be finite and non-negative.'
            )
        return value

    def accept_action(
        self,
        data: str,
        now_sec: float,
    ) -> LegacyActionCommand:
        """Validate and store one x,y,z,heading action message."""
        received_at_sec = self._validate_time(now_sec)
        x, y, z, heading = parse_legacy_action(data)

        command = LegacyActionCommand(
            north_intent=x,
            east_intent=y,
            vertical_intent=z,
            heading_delta_deg=heading,
            received_at_sec=received_at_sec,
        )
        self.last_action = command
        return command

    def accept_takeoff(
        self,
        value: bool,
        now_sec: float,
    ) -> bool:
        """Store a validated takeoff request without acting on it."""
        received_at_sec = self._validate_time(now_sec)
        self.takeoff_requested = parse_legacy_takeoff(value)
        self.last_takeoff_update_sec = received_at_sec
        return self.takeoff_requested

    def action_age_sec(self, now_sec: float) -> Optional[float]:
        """Return age of the last valid action, or None if absent."""
        now = self._validate_time(now_sec)
        if self.last_action is None:
            return None

        age_sec = now - self.last_action.received_at_sec
        if age_sec < 0.0:
            return None
        return age_sec

    def action_is_fresh(self, now_sec: float) -> bool:
        """Return whether a valid action exists within the timeout."""
        age_sec = self.action_age_sec(now_sec)
        return (
            age_sec is not None
            and age_sec <= self.action_timeout_sec
        )
