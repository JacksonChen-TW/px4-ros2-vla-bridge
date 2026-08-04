"""Tests for the validation-only legacy command ROS adapter."""

import json

from std_msgs.msg import Bool, String

from px4_vla_bridge.legacy_command import LegacyCommandState
from px4_vla_bridge.legacy_command_node import LegacyCommandNode


class FakeLogger:
    def __init__(self):
        self.infos = []
        self.warnings = []

    def info(self, message, **kwargs):
        self.infos.append(message)

    def warning(self, message, **kwargs):
        self.warnings.append(message)


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeNode:
    _action_callback = LegacyCommandNode._action_callback
    _takeoff_callback = LegacyCommandNode._takeoff_callback
    _build_status = LegacyCommandNode._build_status
    _publish_status = LegacyCommandNode._publish_status

    def __init__(self):
        self.now_sec = 100.0
        self.command_state = LegacyCommandState(
            action_timeout_sec=120.0
        )
        self.logger = FakeLogger()
        self.status_pub = FakePublisher()

    def _now_seconds(self):
        return self.now_sec

    def get_logger(self):
        return self.logger


def test_valid_action_is_recorded_without_px4_control():
    node = FakeNode()
    msg = String()
    msg.data = '1.0,-2.0,0.25,15'

    LegacyCommandNode._action_callback(node, msg)

    action = node.command_state.last_action
    assert action is not None
    assert action.north_intent == 1.0
    assert action.east_intent == -2.0
    assert action.vertical_intent == 0.25
    assert action.heading_delta_deg == 15.0
    assert node.logger.infos
    assert 'No PX4 command was issued.' in node.logger.infos[-1]


def test_invalid_action_is_rejected():
    node = FakeNode()
    msg = String()
    msg.data = 'invalid'

    LegacyCommandNode._action_callback(node, msg)

    assert node.command_state.last_action is None
    assert node.logger.warnings


def test_takeoff_true_is_only_recorded():
    node = FakeNode()
    msg = Bool()
    msg.data = True

    LegacyCommandNode._takeoff_callback(node, msg)

    assert node.command_state.takeoff_requested is True
    assert node.logger.warnings
    assert 'automatic flight activation is disabled' in (
        node.logger.warnings[-1]
    )


def test_takeoff_false_does_not_mean_land():
    node = FakeNode()
    node.command_state.accept_takeoff(True, now_sec=90.0)

    msg = Bool()
    msg.data = False
    LegacyCommandNode._takeoff_callback(node, msg)

    assert node.command_state.takeoff_requested is False
    assert node.logger.infos
    assert 'No landing command was issued.' in node.logger.infos[-1]


def test_status_reports_missing_action():
    node = FakeNode()

    status = node._build_status(now_sec=100.0)

    assert status['mode'] == 'VALIDATION_ONLY'
    assert status['px4_control_enabled'] is False
    assert status['action_state'] == 'MISSING'
    assert status['action_fresh'] is False
    assert status['last_action'] is None


def test_status_reports_fresh_then_stale_action():
    node = FakeNode()
    node.command_state.accept_action(
        '1,2,0,5',
        now_sec=100.0,
    )

    fresh = node._build_status(now_sec=220.0)
    stale = node._build_status(now_sec=220.001)

    assert fresh['action_state'] == 'FRESH'
    assert fresh['action_fresh'] is True
    assert stale['action_state'] == 'STALE'
    assert stale['action_fresh'] is False


def test_publish_status_outputs_valid_json():
    node = FakeNode()
    node.command_state.accept_action(
        '1,2,0,5',
        now_sec=100.0,
    )

    node._publish_status()

    assert len(node.status_pub.messages) == 1
    payload = json.loads(node.status_pub.messages[0].data)
    assert payload['px4_control_enabled'] is False
    assert payload['action_state'] == 'FRESH'
    assert payload['last_action']['north_intent'] == 1.0
