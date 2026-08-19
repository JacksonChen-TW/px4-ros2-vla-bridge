import json

import pytest

from px4_vla_bridge.vlm_step_schema import (
    VlmStepCommand,
    build_vlm_step_status,
    parse_vlm_step_command,
)


@pytest.mark.parametrize(
    'suggested_move',
    ['forward', 'left', 'right', 'end'],
)
def test_parse_valid_vlm_step_command(suggested_move):
    text = json.dumps(
        {
            'command_id': 7,
            'suggested_move': suggested_move,
        }
    )

    assert parse_vlm_step_command(text) == VlmStepCommand(
        command_id=7,
        suggested_move=suggested_move,
    )


def test_parse_allows_additional_vlm_fields():
    text = json.dumps(
        {
            'command_id': 8,
            'suggested_move': 'left',
            'risk': 'high',
            'obstacle_type': 'tree',
        }
    )

    command = parse_vlm_step_command(text)

    assert command.command_id == 8
    assert command.suggested_move == 'left'


@pytest.mark.parametrize(
    'text',
    [
        'not-json',
        '[]',
        '{}',
        '{"command_id":1}',
        '{"suggested_move":"left"}',
        '{"command_id":true,"suggested_move":"left"}',
        '{"command_id":0,"suggested_move":"left"}',
        '{"command_id":1.5,"suggested_move":"left"}',
        '{"command_id":1,"suggested_move":"backward"}',
        '{"command_id":1,"suggested_move":"LEFT"}',
    ],
)
def test_parse_rejects_invalid_vlm_step_command(text):
    with pytest.raises(ValueError):
        parse_vlm_step_command(text)


def test_build_completed_status():
    payload = json.loads(
        build_vlm_step_status(
            command_id=10,
            suggested_move='right',
            status='completed',
        )
    )

    assert payload == {
        'command_id': 10,
        'suggested_move': 'right',
        'status': 'completed',
    }


def test_build_mission_resumed_status():
    payload = json.loads(
        build_vlm_step_status(
            command_id=11,
            suggested_move='end',
            status='mission_resumed',
        )
    )

    assert payload == {
        'command_id': 11,
        'suggested_move': 'end',
        'status': 'mission_resumed',
    }


def test_build_failed_status_with_limited_reason():
    payload = json.loads(
        build_vlm_step_status(
            command_id=12,
            suggested_move='forward',
            status='failed',
            reason='x' * 200,
        )
    )

    assert payload['status'] == 'failed'
    assert len(payload['reason']) == 128


def test_end_cannot_use_completed_status():
    with pytest.raises(ValueError):
        build_vlm_step_status(
            command_id=1,
            suggested_move='end',
            status='completed',
        )


def test_non_end_cannot_use_mission_resumed_status():
    with pytest.raises(ValueError):
        build_vlm_step_status(
            command_id=1,
            suggested_move='left',
            status='mission_resumed',
        )
