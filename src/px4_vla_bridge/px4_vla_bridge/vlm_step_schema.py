"""JSON schema helpers for VLM single-step flight commands."""

from __future__ import annotations

from dataclasses import dataclass
import json
from typing import Optional


VALID_SUGGESTED_MOVES = (
    'forward',
    'left',
    'right',
    'end',
)

VALID_STEP_STATUSES = (
    'completed',
    'mission_resumed',
    'failed',
)


@dataclass(frozen=True)
class VlmStepCommand:
    """Validated VLM single-step command."""

    command_id: int
    suggested_move: str


def _validate_command_id(command_id: object) -> int:
    if type(command_id) is not int:
        raise ValueError(
            'command_id must be an integer.'
        )

    if command_id <= 0:
        raise ValueError(
            'command_id must be greater than zero.'
        )

    return command_id


def _validate_suggested_move(suggested_move: object) -> str:
    if not isinstance(suggested_move, str):
        raise ValueError(
            'suggested_move must be a string.'
        )

    if suggested_move not in VALID_SUGGESTED_MOVES:
        allowed = ', '.join(VALID_SUGGESTED_MOVES)
        raise ValueError(
            f'suggested_move must be one of: {allowed}.'
        )

    return suggested_move


def parse_vlm_step_command(data: str) -> VlmStepCommand:
    """Parse and validate one VLM single-step command."""

    try:
        payload = json.loads(data)
    except (json.JSONDecodeError, TypeError) as exc:
        raise ValueError(
            'VLM step command must contain valid JSON.'
        ) from exc

    if not isinstance(payload, dict):
        raise ValueError(
            'VLM step command JSON must be an object.'
        )

    if 'command_id' not in payload:
        raise ValueError(
            'VLM step command requires command_id.'
        )

    if 'suggested_move' not in payload:
        raise ValueError(
            'VLM step command requires suggested_move.'
        )

    return VlmStepCommand(
        command_id=_validate_command_id(
            payload['command_id']
        ),
        suggested_move=_validate_suggested_move(
            payload['suggested_move']
        ),
    )


def build_vlm_step_status(
    *,
    command_id: int,
    suggested_move: str,
    status: str,
    reason: Optional[str] = None,
) -> str:
    """Build one flight-controller status response for the VLM."""

    valid_command_id = _validate_command_id(command_id)
    valid_move = _validate_suggested_move(suggested_move)

    if status not in VALID_STEP_STATUSES:
        allowed = ', '.join(VALID_STEP_STATUSES)
        raise ValueError(
            f'status must be one of: {allowed}.'
        )

    if status == 'completed' and valid_move == 'end':
        raise ValueError(
            'end cannot use completed status.'
        )

    if status == 'mission_resumed' and valid_move != 'end':
        raise ValueError(
            'mission_resumed requires suggested_move="end".'
        )

    payload = {
        'command_id': valid_command_id,
        'suggested_move': valid_move,
        'status': status,
    }

    if reason is not None:
        if not isinstance(reason, str):
            raise ValueError(
                'reason must be a string.'
            )

        payload['reason'] = reason[:128]

    return json.dumps(
        payload,
        separators=(',', ':'),
    )
