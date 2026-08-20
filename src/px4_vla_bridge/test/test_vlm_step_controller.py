import json
import time

import pytest
from px4_msgs.msg import (
    VehicleCommand,
    VehicleCommandAck,
    VehicleStatus,
)

from std_srvs.srv import Trigger

from px4_vla_bridge.vlm_step_controller import (
    VlmControllerState,
    VlmStepController,
)
from px4_vla_bridge.vlm_step_schema import VlmStepCommand
from px4_vla_bridge.vlm_step_state import (
    HoldSetpoint,
    calculate_step_plan,
)


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class FakeLogger:
    def __init__(self):
        self.info_messages = []
        self.warning_messages = []

    def info(self, message):
        self.info_messages.append(message)

    def warning(self, message):
        self.warning_messages.append(message)


class FakePosition:
    xy_valid = True
    z_valid = True
    v_xy_valid = True
    v_z_valid = True
    heading_good_for_control = True

    x = 0.0
    y = 0.0
    z = -3.0

    vx = 0.0
    vy = 0.0
    vz = 0.0

    heading = 0.0


class FakeStatus:
    arming_state = VehicleStatus.ARMING_STATE_ARMED
    nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_MISSION


class FakeMsg:
    def __init__(self, data):
        self.data = data


def make_callback_node():
    node = object.__new__(VlmStepController)

    node.execution_enabled = False
    node.state = VlmControllerState.MISSION
    node.state_entered_at = time.monotonic()

    node.active_command = None
    node.step_plan = None
    node.hold_setpoint = None
    node.error_hold_setpoint = None
    node.local_position = None
    node.step_started_at = None
    node.stable_cycles = 0

    node.last_command_id = 0
    node.status_cache = {}
    node.last_failure_reason = None
    node.step_status_pub = FakePublisher()

    logger = FakeLogger()
    node.get_logger = lambda: logger

    return node, logger


def test_disabled_controller_validates_without_execution():
    node, _logger = make_callback_node()

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":1,'
            '"suggested_move":"left"}'
        )
    )

    assert node.state == VlmControllerState.MISSION
    assert node.active_command is None
    assert len(node.step_status_pub.messages) == 1

    payload = json.loads(
        node.step_status_pub.messages[0].data
    )

    assert payload == {
        'command_id': 1,
        'suggested_move': 'left',
        'status': 'failed',
        'reason': 'execution_disabled',
    }


def test_invalid_json_is_rejected_without_status():
    node, logger = make_callback_node()

    node._vlm_result_callback(
        FakeMsg('not-json')
    )

    assert node.step_status_pub.messages == []
    assert len(logger.warning_messages) == 1


def test_cached_status_is_republished_for_duplicate():
    node, _logger = make_callback_node()

    cached = (
        '{"command_id":5,"suggested_move":"right",'
        '"status":"completed"}'
    )
    node.last_command_id = 5
    node.status_cache[5] = cached

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":5,'
            '"suggested_move":"right"}'
        )
    )

    assert len(node.step_status_pub.messages) == 1
    assert node.step_status_pub.messages[0].data == cached


def test_first_movement_requires_started_session():
    node, _logger = make_callback_node()

    node.execution_enabled = True

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":10,'
            '"suggested_move":"right"}'
        )
    )

    assert node.state == VlmControllerState.MISSION
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 10,
        'suggested_move': 'right',
        'status': 'failed',
        'reason': 'session_not_started',
    }


def test_next_movement_starts_from_waiting_vlm():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node.step_distance_m = 1.0
    node.local_position = FakePosition()

    node._telemetry_ready = lambda: True
    node._is_armed = lambda: True
    node._is_offboard = lambda: True

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":11,'
            '"suggested_move":"forward"}'
        )
    )

    assert node.state == VlmControllerState.EXECUTING_STEP
    assert node.step_started_at is not None
    assert node.step_plan.target_x == pytest.approx(1.0)
    assert node.step_plan.target_y == pytest.approx(0.0)


def test_end_from_waiting_vlm_requests_mission():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM

    node._telemetry_ready = lambda: True
    node._is_armed = lambda: True
    node._is_offboard = lambda: True

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":12,'
            '"suggested_move":"end"}'
        )
    )

    assert node.state == VlmControllerState.REQUEST_MISSION
    assert node.active_command == VlmStepCommand(
        command_id=12,
        suggested_move='end',
    )


def test_end_outside_waiting_vlm_is_rejected():
    node, _logger = make_callback_node()

    node.execution_enabled = True

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":13,'
            '"suggested_move":"end"}'
        )
    )

    payload = json.loads(
        node.step_status_pub.messages[0].data
    )

    assert payload['status'] == 'failed'
    assert payload['reason'] == 'end_requires_waiting_vlm_state'
    assert node.state == VlmControllerState.MISSION


def test_executing_step_completes_and_enters_waiting_vlm():
    node, _logger = make_callback_node()

    plan = calculate_step_plan(
        suggested_move='forward',
        start_x=0.0,
        start_y=0.0,
        start_z=-3.0,
        yaw=0.0,
    )

    class PositionAtTarget(FakePosition):
        x = 1.0
        y = 0.0
        z = -3.0

    class OffboardStatus(FakeStatus):
        nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD

    node.execution_enabled = True
    node.state = VlmControllerState.EXECUTING_STEP
    node.active_command = VlmStepCommand(
        command_id=20,
        suggested_move='forward',
    )
    node.step_plan = plan
    node.step_started_at = time.monotonic() - 2.0
    node.local_position = PositionAtTarget()
    node.vehicle_status = OffboardStatus()

    node.step_timeout_sec = 8.0
    node.step_speed_m_s = 1.0
    node.position_tolerance_m = 0.15
    node.vertical_tolerance_m = 0.15
    node.velocity_tolerance_m_s = 0.15
    node.stable_time_sec = 0.1
    node.control_rate_hz = 10.0

    node.trajectory_pub = FakePublisher()
    node._now_us = lambda: 123456

    node._run_executing_step(time.monotonic())

    assert node.state == VlmControllerState.WAITING_VLM
    assert node.active_command is None
    assert len(node.step_status_pub.messages) == 1

    payload = json.loads(
        node.step_status_pub.messages[0].data
    )

    assert payload == {
        'command_id': 20,
        'suggested_move': 'forward',
        'status': 'completed',
    }


def test_mission_confirmation_publishes_resumed_status():
    node, _logger = make_callback_node()

    node.state = VlmControllerState.REQUEST_MISSION
    node.active_command = VlmStepCommand(
        command_id=21,
        suggested_move='end',
    )
    node.step_plan = calculate_step_plan(
        suggested_move='left',
        start_x=0.0,
        start_y=0.0,
        start_z=-3.0,
        yaw=0.0,
    )
    node.step_started_at = time.monotonic()
    node.trajectory_pub = FakePublisher()
    node._now_us = lambda: 123456
    node._is_auto_mission = lambda: True

    node._run_request_mission(time.monotonic())

    assert node.state == VlmControllerState.MISSION
    assert node.active_command is None
    assert node.step_plan is None

    payload = json.loads(
        node.step_status_pub.messages[0].data
    )

    assert payload == {
        'command_id': 21,
        'suggested_move': 'end',
        'status': 'mission_resumed',
    }


def test_telemetry_requires_good_heading():
    node, _logger = make_callback_node()

    class BadHeadingPosition(FakePosition):
        heading_good_for_control = False

    node.vehicle_status = FakeStatus()
    node.local_position = BadHeadingPosition()
    node.last_status_rx_at = time.monotonic()
    node.last_position_rx_at = time.monotonic()
    node.telemetry_timeout_sec = 1.5

    assert not node._telemetry_ready()


def test_trajectory_setpoint_contains_position_and_velocity():
    node, _logger = make_callback_node()

    node.trajectory_pub = FakePublisher()
    node._now_us = lambda: 123456

    node._publish_trajectory_setpoint(
        x=1.0,
        y=2.0,
        z=-3.0,
        vx=0.5,
        vy=-0.25,
        vz=0.0,
        yaw=0.75,
    )

    message = node.trajectory_pub.messages[0]

    assert list(message.position) == pytest.approx(
        [1.0, 2.0, -3.0]
    )
    assert list(message.velocity) == pytest.approx(
        [0.5, -0.25, 0.0]
    )
    assert message.yaw == pytest.approx(0.75)


def _last_status_payload(node):
    assert len(node.step_status_pub.messages) >= 1
    return json.loads(node.step_status_pub.messages[-1].data)



def test_waiting_vlm_rejects_missing_telemetry():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node._telemetry_ready = lambda: False

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":20,'
            '"suggested_move":"forward"}'
        )
    )

    assert node.state == VlmControllerState.WAITING_VLM
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 20,
        'suggested_move': 'forward',
        'status': 'failed',
        'reason': 'telemetry_not_ready',
    }


def test_waiting_vlm_rejects_unarmed_vehicle():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node._telemetry_ready = lambda: True
    node._is_armed = lambda: False

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":21,'
            '"suggested_move":"left"}'
        )
    )

    assert node.state == VlmControllerState.WAITING_VLM
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 21,
        'suggested_move': 'left',
        'status': 'failed',
        'reason': 'vehicle_not_armed',
    }


def test_waiting_vlm_rejects_when_offboard_is_not_active():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node._telemetry_ready = lambda: True
    node._is_armed = lambda: True
    node._is_offboard = lambda: False

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":22,'
            '"suggested_move":"right"}'
        )
    )

    assert node.state == VlmControllerState.WAITING_VLM
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 22,
        'suggested_move': 'right',
        'status': 'failed',
        'reason': 'offboard_not_active',
    }

def test_new_command_is_rejected_while_controller_busy():
    node, _logger = make_callback_node()

    active = VlmStepCommand(
        command_id=23,
        suggested_move='forward',
    )

    node.execution_enabled = True
    node.state = VlmControllerState.REQUEST_OFFBOARD
    node.active_command = active
    node.last_command_id = 23

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":24,'
            '"suggested_move":"left"}'
        )
    )

    assert node.state == VlmControllerState.REQUEST_OFFBOARD
    assert node.active_command == active
    assert _last_status_payload(node) == {
        'command_id': 24,
        'suggested_move': 'left',
        'status': 'failed',
        'reason': 'controller_busy',
    }

def _make_executing_step_node(command_id):
    node, logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.EXECUTING_STEP
    node.active_command = VlmStepCommand(
        command_id=command_id,
        suggested_move='forward',
    )
    node.step_plan = calculate_step_plan(
        suggested_move='forward',
        start_x=0.0,
        start_y=0.0,
        start_z=-3.0,
        yaw=0.0,
    )
    node.step_started_at = time.monotonic()
    node.local_position = FakePosition()

    return node, logger


def test_active_command_fails_when_vehicle_disarms():
    node, _logger = _make_executing_step_node(30)

    node._is_armed = lambda: False

    node._run_executing_step(time.monotonic())

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert node.error_hold_setpoint is None
    assert _last_status_payload(node) == {
        'command_id': 30,
        'suggested_move': 'forward',
        'status': 'failed',
        'reason': 'vehicle_disarmed',
    }


def test_active_command_fails_when_offboard_is_lost():
    node, _logger = _make_executing_step_node(31)

    node._is_armed = lambda: True
    node._is_offboard = lambda: False

    node._run_executing_step(time.monotonic())

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert node.error_hold_setpoint is None
    assert _last_status_payload(node) == {
        'command_id': 31,
        'suggested_move': 'forward',
        'status': 'failed',
        'reason': 'offboard_lost',
    }


def test_active_command_fails_on_step_timeout():
    node, _logger = _make_executing_step_node(32)

    node._is_armed = lambda: True
    node._is_offboard = lambda: True
    node.step_timeout_sec = 8.0
    node.step_started_at = time.monotonic() - 9.0

    node._run_executing_step(time.monotonic())

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert node.error_hold_setpoint == HoldSetpoint(
        x=0.0,
        y=0.0,
        z=-3.0,
        yaw=0.0,
    )
    assert _last_status_payload(node) == {
        'command_id': 32,
        'suggested_move': 'forward',
        'status': 'failed',
        'reason': 'step_timeout',
    }


def test_active_command_fails_when_telemetry_times_out():
    node, _logger = _make_executing_step_node(33)

    node.heartbeat_started_at = time.monotonic()
    node._telemetry_ready = lambda now=None: False

    node._control_tick()

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert node.heartbeat_started_at is None
    assert node.error_hold_setpoint is None
    assert _last_status_payload(node) == {
        'command_id': 33,
        'suggested_move': 'forward',
        'status': 'failed',
        'reason': 'telemetry_timeout',
    }

def test_waiting_vlm_enters_error_when_vehicle_disarms():
    node, logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node.heartbeat_started_at = None

    node._telemetry_ready = lambda now=None: True
    node._is_armed = lambda: False

    node._control_tick()

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert node.error_hold_setpoint is None
    assert node.step_status_pub.messages == []
    assert 'vehicle_disarmed' in logger.info_messages[-1]


def test_waiting_vlm_enters_error_when_offboard_is_lost():
    node, logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node.heartbeat_started_at = None

    node._telemetry_ready = lambda now=None: True
    node._is_armed = lambda: True
    node._is_offboard = lambda: False

    node._control_tick()

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert node.error_hold_setpoint is None
    assert node.step_status_pub.messages == []
    assert 'offboard_lost' in logger.info_messages[-1]


def test_request_offboard_fails_on_mode_timeout():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.REQUEST_OFFBOARD
    node.state_entered_at = time.monotonic() - 2.0
    node.active_command = VlmStepCommand(
        command_id=34,
        suggested_move='right',
    )
    node.local_position = FakePosition()
    node.step_plan = None

    node.mode_timeout_sec = 1.0
    node.trajectory_pub = FakePublisher()
    node._now_us = lambda: 123456
    node._is_offboard = lambda: False

    node._run_request_offboard(time.monotonic())

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 34,
        'suggested_move': 'right',
        'status': 'failed',
        'reason': 'offboard_mode_timeout',
    }


def test_request_mission_fails_on_mode_timeout():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.REQUEST_MISSION
    node.state_entered_at = time.monotonic() - 2.0
    node.active_command = VlmStepCommand(
        command_id=35,
        suggested_move='end',
    )
    node.step_plan = calculate_step_plan(
        suggested_move='forward',
        start_x=0.0,
        start_y=0.0,
        start_z=-3.0,
        yaw=0.0,
    )

    node.mode_timeout_sec = 1.0
    node.trajectory_pub = FakePublisher()
    node._now_us = lambda: 123456
    node._is_auto_mission = lambda: False

    node._run_request_mission(time.monotonic())

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 35,
        'suggested_move': 'end',
        'status': 'failed',
        'reason': 'mission_mode_timeout',
    }

@pytest.mark.parametrize(
    'result',
    [
        VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED,
        VehicleCommandAck.VEHICLE_CMD_RESULT_UNSUPPORTED,
        VehicleCommandAck.VEHICLE_CMD_RESULT_FAILED,
        VehicleCommandAck.VEHICLE_CMD_RESULT_CANCELLED,
    ],
)
def test_terminal_ack_rejects_offboard_request(result):
    node, _logger = make_callback_node()

    node.state = VlmControllerState.REQUEST_OFFBOARD
    node.active_command = VlmStepCommand(
        command_id=40,
        suggested_move='forward',
    )

    ack = VehicleCommandAck()
    ack.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
    ack.result = result

    node._command_ack_callback(ack)

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 40,
        'suggested_move': 'forward',
        'status': 'failed',
        'reason': 'offboard_mode_rejected',
    }


@pytest.mark.parametrize(
    'result',
    [
        VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED,
        VehicleCommandAck.VEHICLE_CMD_RESULT_UNSUPPORTED,
        VehicleCommandAck.VEHICLE_CMD_RESULT_FAILED,
        VehicleCommandAck.VEHICLE_CMD_RESULT_CANCELLED,
    ],
)
def test_terminal_ack_rejects_mission_request(result):
    node, _logger = make_callback_node()

    node.state = VlmControllerState.REQUEST_MISSION
    node.active_command = VlmStepCommand(
        command_id=41,
        suggested_move='end',
    )

    ack = VehicleCommandAck()
    ack.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
    ack.result = result

    node._command_ack_callback(ack)

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 41,
        'suggested_move': 'end',
        'status': 'failed',
        'reason': 'mission_mode_rejected',
    }


@pytest.mark.parametrize(
    'result',
    [
        VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
        (
            VehicleCommandAck
            .VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED
        ),
        VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS,
    ],
)
def test_non_terminal_mode_ack_keeps_request_active(result):
    node, _logger = make_callback_node()

    command = VlmStepCommand(
        command_id=42,
        suggested_move='right',
    )
    node.state = VlmControllerState.REQUEST_OFFBOARD
    node.active_command = command

    ack = VehicleCommandAck()
    ack.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
    ack.result = result

    node._command_ack_callback(ack)

    assert node.state == VlmControllerState.REQUEST_OFFBOARD
    assert node.active_command == command
    assert node.step_status_pub.messages == []

def test_end_rejects_missing_telemetry():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node._telemetry_ready = lambda: False

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":50,'
            '"suggested_move":"end"}'
        )
    )

    assert node.state == VlmControllerState.WAITING_VLM
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 50,
        'suggested_move': 'end',
        'status': 'failed',
        'reason': 'telemetry_not_ready',
    }


def test_end_rejects_unarmed_vehicle():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node._telemetry_ready = lambda: True
    node._is_armed = lambda: False

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":51,'
            '"suggested_move":"end"}'
        )
    )

    assert node.state == VlmControllerState.WAITING_VLM
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 51,
        'suggested_move': 'end',
        'status': 'failed',
        'reason': 'vehicle_not_armed',
    }


def test_end_rejects_when_offboard_is_not_active():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node._telemetry_ready = lambda: True
    node._is_armed = lambda: True
    node._is_offboard = lambda: False

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":52,'
            '"suggested_move":"end"}'
        )
    )

    assert node.state == VlmControllerState.WAITING_VLM
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 52,
        'suggested_move': 'end',
        'status': 'failed',
        'reason': 'offboard_not_active',
    }

def test_cached_command_id_conflict_is_rejected():
    node, _logger = make_callback_node()

    cached = (
        '{"command_id":60,"suggested_move":"right",'
        '"status":"completed"}'
    )
    node.last_command_id = 60
    node.status_cache[60] = cached

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":60,'
            '"suggested_move":"left"}'
        )
    )

    assert _last_status_payload(node) == {
        'command_id': 60,
        'suggested_move': 'left',
        'status': 'failed',
        'reason': 'command_id_conflict',
    }
    assert node.status_cache[60] == cached
    assert node.last_command_id == 60


def test_repeated_active_command_is_ignored():
    node, _logger = make_callback_node()

    command = VlmStepCommand(
        command_id=61,
        suggested_move='forward',
    )
    node.execution_enabled = True
    node.state = VlmControllerState.EXECUTING_STEP
    node.active_command = command
    node.last_command_id = 61

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":61,'
            '"suggested_move":"forward"}'
        )
    )

    assert node.state == VlmControllerState.EXECUTING_STEP
    assert node.active_command == command
    assert node.step_status_pub.messages == []


def test_active_command_id_conflict_fails_active_step():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.EXECUTING_STEP
    node.active_command = VlmStepCommand(
        command_id=62,
        suggested_move='left',
    )
    node.last_command_id = 62

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":62,'
            '"suggested_move":"right"}'
        )
    )

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert _last_status_payload(node) == {
        'command_id': 62,
        'suggested_move': 'left',
        'status': 'failed',
        'reason': 'command_id_conflict',
    }


def test_uncached_older_command_id_is_rejected_as_stale():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.last_command_id = 70

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":69,'
            '"suggested_move":"forward"}'
        )
    )

    assert node.state == VlmControllerState.MISSION
    assert node.active_command is None
    assert node.last_command_id == 70
    assert _last_status_payload(node) == {
        'command_id': 69,
        'suggested_move': 'forward',
        'status': 'failed',
        'reason': 'stale_command_id',
    }


def test_status_cache_keeps_only_latest_32_ids():
    node, _logger = make_callback_node()

    for command_id in range(1, 34):
        node._publish_status(
            VlmStepCommand(
                command_id=command_id,
                suggested_move='right',
            ),
            status='completed',
        )

    assert len(node.status_cache) == 32
    assert min(node.status_cache) == 2
    assert max(node.status_cache) == 33
    assert 1 not in node.status_cache
    assert node.last_command_id == 33

def test_controller_status_contains_runtime_snapshot():
    node, _logger = make_callback_node()

    class OffboardStatus(FakeStatus):
        nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD

    node.execution_enabled = True
    node.state = VlmControllerState.EXECUTING_STEP
    node.active_command = VlmStepCommand(
        command_id=80,
        suggested_move='forward',
    )
    node.last_command_id = 80
    node.vehicle_status = OffboardStatus()
    node.local_position = FakePosition()
    node.step_plan = calculate_step_plan(
        suggested_move='forward',
        start_x=0.0,
        start_y=0.0,
        start_z=-3.0,
        yaw=0.0,
    )
    node.last_failure_reason = None

    node._now_us = lambda: 123456
    node._telemetry_ready = lambda: True

    node.controller_status_pub = FakePublisher()
    node._publish_controller_status()

    assert len(node.controller_status_pub.messages) == 1

    payload = json.loads(
        node.controller_status_pub.messages[0].data
    )

    assert payload == {
        'timestamp_us': 123456,
        'state': 'EXECUTING_STEP',
        'ready_for_vlm': False,
        'execution_enabled': True,
        'telemetry_ready': True,
        'armed': True,
        'nav_state': (
            VehicleStatus.NAVIGATION_STATE_OFFBOARD
        ),
        'offboard': True,
        'auto_mission': False,
        'active_command': {
            'command_id': 80,
            'suggested_move': 'forward',
        },
        'last_command_id': 80,
        'current_position': {
            'x': 0.0,
            'y': 0.0,
            'z': -3.0,
            'vx': 0.0,
            'vy': 0.0,
            'vz': 0.0,
            'heading': 0.0,
        },
        'step_target': {
            'x': 1.0,
            'y': 0.0,
            'z': -3.0,
            'yaw': 0.0,
        },
        'hold_target': None,
        'last_failure_reason': None,
    }


def test_controller_status_handles_missing_telemetry():
    node, _logger = make_callback_node()

    node.execution_enabled = False
    node.vehicle_status = None
    node.local_position = None
    node.step_plan = None
    node._now_us = lambda: 654321
    node._telemetry_ready = lambda: False

    payload = node._build_controller_status_payload()

    assert payload == {
        'timestamp_us': 654321,
        'state': 'MISSION',
        'ready_for_vlm': False,
        'execution_enabled': False,
        'telemetry_ready': False,
        'armed': False,
        'nav_state': None,
        'offboard': False,
        'auto_mission': False,
        'active_command': None,
        'last_command_id': 0,
        'current_position': None,
        'step_target': None,
        'hold_target': None,
        'last_failure_reason': None,
    }



def test_failure_reason_clears_when_new_command_is_accepted():
    node, _logger = make_callback_node()

    failed_command = VlmStepCommand(
        command_id=81,
        suggested_move='left',
    )
    node._publish_failed_status(
        failed_command,
        'test_failure',
    )

    assert node.last_failure_reason == 'test_failure'

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node.local_position = FakePosition()
    node.step_distance_m = 1.0

    node._telemetry_ready = lambda: True
    node._is_armed = lambda: True
    node._is_offboard = lambda: True

    node._vlm_result_callback(
        FakeMsg(
            '{"command_id":82,'
            '"suggested_move":"right"}'
        )
    )

    assert node.state == VlmControllerState.EXECUTING_STEP
    assert node.active_command == VlmStepCommand(
        command_id=82,
        suggested_move='right',
    )
    assert node.last_failure_reason is None

def test_start_session_accepts_ready_auto_mission():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node._telemetry_ready = lambda: True
    node._is_armed = lambda: True
    node._is_auto_mission = lambda: True

    response = node._start_session_service(
        Trigger.Request(),
        Trigger.Response(),
    )

    assert response.success is True
    assert 'WAITING_VLM' in response.message
    assert node.state == VlmControllerState.REQUEST_OFFBOARD
    assert node.active_command is None
    assert node.step_plan is None
    assert node.hold_setpoint is None
    assert node.last_failure_reason is None


@pytest.mark.parametrize(
    'failure_case,expected_text',
    [
        ('disabled', 'execution is disabled'),
        ('wrong_state', 'WAITING_VLM'),
        ('telemetry', 'telemetry is not ready'),
        ('unarmed', 'vehicle is not armed'),
        ('not_mission', 'AUTO.MISSION'),
    ],
)
def test_start_session_rejects_invalid_prerequisite(
    failure_case,
    expected_text,
):
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node._telemetry_ready = lambda: True
    node._is_armed = lambda: True
    node._is_auto_mission = lambda: True

    if failure_case == 'disabled':
        node.execution_enabled = False
    elif failure_case == 'wrong_state':
        node.state = VlmControllerState.WAITING_VLM
    elif failure_case == 'telemetry':
        node._telemetry_ready = lambda: False
    elif failure_case == 'unarmed':
        node._is_armed = lambda: False
    elif failure_case == 'not_mission':
        node._is_auto_mission = lambda: False

    original_state = node.state

    response = node._start_session_service(
        Trigger.Request(),
        Trigger.Response(),
    )

    assert response.success is False
    assert expected_text in response.message
    assert node.state == original_state
    assert node.active_command is None
    assert node.hold_setpoint is None


def test_offboard_confirmation_captures_fixed_hold():
    node, _logger = make_callback_node()

    class LatestPosition(FakePosition):
        x = 5.0
        y = -2.0
        z = -4.0
        heading = 0.75

    node.execution_enabled = True
    node.state = VlmControllerState.REQUEST_OFFBOARD
    node.active_command = None
    node.local_position = LatestPosition()
    node.step_plan = None
    node.hold_setpoint = None
    node.trajectory_pub = FakePublisher()
    node._now_us = lambda: 123456
    node._is_offboard = lambda: True

    node._run_request_offboard(time.monotonic())

    assert node.state == VlmControllerState.WAITING_VLM
    assert node.active_command is None
    assert node.step_plan is None
    assert node.step_started_at is None
    assert node.hold_setpoint == HoldSetpoint(
        x=5.0,
        y=-2.0,
        z=-4.0,
        yaw=0.75,
    )


def test_waiting_vlm_publishes_fixed_hold_setpoint():
    node, _logger = make_callback_node()

    node.hold_setpoint = HoldSetpoint(
        x=5.0,
        y=-2.0,
        z=-4.0,
        yaw=0.75,
    )
    node.trajectory_pub = FakePublisher()
    node._now_us = lambda: 123456

    node._publish_hold_setpoint()

    message = node.trajectory_pub.messages[0]

    assert list(message.position) == pytest.approx(
        [5.0, -2.0, -4.0]
    )
    assert list(message.velocity) == pytest.approx(
        [0.0, 0.0, 0.0]
    )
    assert message.yaw == pytest.approx(0.75)

def test_waiting_vlm_timeout_enters_error():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node.state_entered_at = time.monotonic() - 91.0
    node.vlm_decision_timeout_sec = 90.0
    node.hold_setpoint = HoldSetpoint(
        x=1.0,
        y=2.0,
        z=-3.0,
        yaw=0.5,
    )

    class WaitingPosition(FakePosition):
        x = 1.05
        y = 1.95
        z = -3.02
        heading = 0.5

    node.local_position = WaitingPosition()
    node.trajectory_pub = FakePublisher()
    node._now_us = lambda: 123456

    node._run_waiting_vlm(time.monotonic())

    assert node.state == VlmControllerState.ERROR
    assert node.active_command is None
    assert node.last_failure_reason == (
        'vlm_decision_timeout'
    )
    assert node.error_hold_setpoint == HoldSetpoint(
        x=1.05,
        y=1.95,
        z=-3.02,
        yaw=0.5,
    )
    assert node.step_status_pub.messages == []
    assert len(node.trajectory_pub.messages) == 1
    assert list(
        node.trajectory_pub.messages[0].position
    ) == pytest.approx([1.0, 2.0, -3.0])


def test_error_continues_fixed_hold_when_offboard_is_active():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.ERROR
    node.heartbeat_started_at = None
    node.hold_setpoint = HoldSetpoint(
        x=9.0,
        y=9.0,
        z=-9.0,
        yaw=1.0,
    )
    node.error_hold_setpoint = HoldSetpoint(
        x=1.0,
        y=2.0,
        z=-3.0,
        yaw=0.5,
    )

    node.offboard_mode_pub = FakePublisher()
    node.trajectory_pub = FakePublisher()
    node._now_us = lambda: 123456
    node._telemetry_ready = lambda now=None: True
    node._is_offboard = lambda: True

    node._control_tick()

    assert node.state == VlmControllerState.ERROR
    assert len(node.offboard_mode_pub.messages) == 1
    assert len(node.trajectory_pub.messages) == 1
    assert list(
        node.trajectory_pub.messages[0].position
    ) == pytest.approx([1.0, 2.0, -3.0])
    assert list(
        node.trajectory_pub.messages[0].velocity
    ) == pytest.approx([0.0, 0.0, 0.0])

def test_waiting_vlm_status_reports_ready_and_hold_target():
    node, _logger = make_callback_node()

    class OffboardStatus(FakeStatus):
        nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD

    node.execution_enabled = True
    node.state = VlmControllerState.WAITING_VLM
    node.vehicle_status = OffboardStatus()
    node.local_position = FakePosition()
    node.hold_setpoint = HoldSetpoint(
        x=1.0,
        y=2.0,
        z=-3.0,
        yaw=0.5,
    )

    node._now_us = lambda: 123456
    node._telemetry_ready = lambda: True

    payload = node._build_controller_status_payload()

    assert payload['state'] == 'WAITING_VLM'
    assert payload['ready_for_vlm'] is True
    assert payload['armed'] is True
    assert payload['offboard'] is True
    assert payload['hold_target'] == {
        'x': 1.0,
        'y': 2.0,
        'z': -3.0,
        'yaw': 0.5,
    }

def test_error_without_safe_hold_does_not_publish_trajectory():
    node, _logger = make_callback_node()

    node.execution_enabled = True
    node.state = VlmControllerState.ERROR
    node.heartbeat_started_at = None

    # A normal VLM hold must never be reused as an ERROR hold.
    node.hold_setpoint = HoldSetpoint(
        x=8.0,
        y=8.0,
        z=-8.0,
        yaw=1.0,
    )
    node.error_hold_setpoint = None

    node.offboard_mode_pub = FakePublisher()
    node.trajectory_pub = FakePublisher()
    node._now_us = lambda: 123456
    node._telemetry_ready = lambda now=None: True
    node._is_offboard = lambda: True

    node._control_tick()

    assert node.state == VlmControllerState.ERROR
    assert node.offboard_mode_pub.messages == []
    assert node.trajectory_pub.messages == []

def test_error_status_reports_only_safe_error_hold():
    node, _logger = make_callback_node()

    class OffboardStatus(FakeStatus):
        nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD

    node.execution_enabled = True
    node.state = VlmControllerState.ERROR
    node.vehicle_status = OffboardStatus()
    node.local_position = FakePosition()
    node.hold_setpoint = HoldSetpoint(
        x=9.0,
        y=9.0,
        z=-9.0,
        yaw=1.0,
    )
    node.error_hold_setpoint = HoldSetpoint(
        x=1.0,
        y=2.0,
        z=-3.0,
        yaw=0.5,
    )
    node.last_failure_reason = 'step_timeout'

    node._now_us = lambda: 777777
    node._telemetry_ready = lambda: True

    payload = node._build_controller_status_payload()

    assert payload['state'] == 'ERROR'
    assert payload['ready_for_vlm'] is False
    assert payload['offboard'] is True
    assert payload['hold_target'] == {
        'x': 1.0,
        'y': 2.0,
        'z': -3.0,
        'yaw': 0.5,
    }
    assert payload['last_failure_reason'] == (
        'step_timeout'
    )


def test_error_status_hides_unsafe_normal_hold():
    node, _logger = make_callback_node()

    class OffboardStatus(FakeStatus):
        nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD

    node.execution_enabled = True
    node.state = VlmControllerState.ERROR
    node.vehicle_status = OffboardStatus()
    node.local_position = FakePosition()
    node.hold_setpoint = HoldSetpoint(
        x=9.0,
        y=9.0,
        z=-9.0,
        yaw=1.0,
    )
    node.error_hold_setpoint = None
    node.last_failure_reason = 'telemetry_timeout'

    node._now_us = lambda: 888888
    node._telemetry_ready = lambda: True

    payload = node._build_controller_status_payload()

    assert payload['state'] == 'ERROR'
    assert payload['ready_for_vlm'] is False
    assert payload['hold_target'] is None
    assert payload['last_failure_reason'] == (
        'telemetry_timeout'
    )

def test_error_hold_capture_rejects_missing_position():
    node, _logger = make_callback_node()

    node.local_position = None
    node.error_hold_setpoint = HoldSetpoint(
        x=1.0,
        y=2.0,
        z=-3.0,
        yaw=0.5,
    )

    assert node._capture_current_error_hold() is False
    assert node.error_hold_setpoint is None


@pytest.mark.parametrize(
    'invalid_field',
    [
        'xy_valid',
        'z_valid',
        'heading_good_for_control',
    ],
)
def test_error_hold_capture_rejects_invalid_position_flag(
    invalid_field,
):
    node, _logger = make_callback_node()

    position = FakePosition()
    setattr(position, invalid_field, False)
    node.local_position = position

    assert node._capture_current_error_hold() is False
    assert node.error_hold_setpoint is None


def test_error_hold_capture_rejects_non_finite_position():
    node, _logger = make_callback_node()

    position = FakePosition()
    position.x = float('nan')
    node.local_position = position

    assert node._capture_current_error_hold() is False
    assert node.error_hold_setpoint is None
