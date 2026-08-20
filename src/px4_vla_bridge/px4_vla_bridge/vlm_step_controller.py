#!/usr/bin/env python3
"""PX4 controller for VLM-guided one-metre avoidance steps."""

from __future__ import annotations

from enum import Enum
import json
import math
import time
from typing import Optional

import rclpy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String
from std_srvs.srv import Trigger

from px4_vla_bridge.vlm_step_schema import (
    VlmStepCommand,
    build_vlm_step_status,
    parse_vlm_step_command,
)
from px4_vla_bridge.vlm_step_state import (
    HoldSetpoint,
    StepPlan,
    calculate_step_plan,
    capture_hold_setpoint,
    calculate_step_reference,
    step_completion_condition,
)


class VlmControllerState(str, Enum):
    """Runtime states for VLM single-step control."""

    MISSION = 'MISSION'
    REQUEST_OFFBOARD = 'REQUEST_OFFBOARD'
    WAITING_VLM = 'WAITING_VLM'
    EXECUTING_STEP = 'EXECUTING_STEP'
    REQUEST_MISSION = 'REQUEST_MISSION'
    ERROR = 'ERROR'


class VlmStepController(Node):
    """Execute one body-relative movement for each VLM command."""

    def __init__(
        self,
        *,
        parameter_overrides=None,
    ) -> None:
        super().__init__(
            'vlm_step_controller',
            parameter_overrides=parameter_overrides,
        )

        self._declare_parameters()
        self._read_parameters()
        self._validate_parameters()

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        model_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode,
            self._px4_topic('in/offboard_control_mode'),
            px4_qos,
        )
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint,
            self._px4_topic('in/trajectory_setpoint'),
            px4_qos,
        )
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            self._px4_topic('in/vehicle_command'),
            px4_qos,
        )
        self.step_status_pub = self.create_publisher(
            String,
            '/vlm/step_status',
            model_qos,
        )
        self.controller_status_pub = self.create_publisher(
            String,
            '/vlm/controller_status',
            model_qos,
        )

        self.create_service(
            Trigger,
            '/vlm/start_session',
            self._start_session_service,
        )

        self.create_subscription(
            String,
            '/vlm/result',
            self._vlm_result_callback,
            model_qos,
        )
        self.create_subscription(
            VehicleStatus,
            self._versioned_px4_topic(
                'out/vehicle_status',
                VehicleStatus,
            ),
            self._vehicle_status_callback,
            px4_qos,
        )
        self.create_subscription(
            VehicleLocalPosition,
            self._versioned_px4_topic(
                'out/vehicle_local_position',
                VehicleLocalPosition,
            ),
            self._local_position_callback,
            px4_qos,
        )
        self.create_subscription(
            VehicleCommandAck,
            self._versioned_px4_topic(
                'out/vehicle_command_ack',
                VehicleCommandAck,
            ),
            self._command_ack_callback,
            px4_qos,
        )

        self.state = VlmControllerState.MISSION
        self.state_entered_at = time.monotonic()

        self.vehicle_status: Optional[VehicleStatus] = None
        self.local_position: Optional[VehicleLocalPosition] = None
        self.last_status_rx_at: Optional[float] = None
        self.last_position_rx_at: Optional[float] = None

        self.active_command: Optional[VlmStepCommand] = None
        self.step_plan: Optional[StepPlan] = None
        self.hold_setpoint: Optional[HoldSetpoint] = None
        self.error_hold_setpoint: Optional[HoldSetpoint] = None
        self.step_started_at: Optional[float] = None
        self.stable_cycles = 0

        self.last_command_id = 0
        self.status_cache: dict[int, str] = {}
        self.last_failure_reason: Optional[str] = None

        self.heartbeat_started_at: Optional[float] = None
        self.last_vehicle_command_at = 0.0

        self.timer = self.create_timer(
            1.0 / self.control_rate_hz,
            self._control_tick,
        )
        self.status_timer = self.create_timer(
            1.0 / self.status_publish_rate_hz,
            self._publish_controller_status,
        )

        if self.execution_enabled:
            self.get_logger().warning(
                'VLM step execution is ENABLED.'
            )
        else:
            self.get_logger().warning(
                'VLM step execution is disabled; '
                'commands will only be validated.'
            )

    def _declare_parameters(self) -> None:
        self.declare_parameter('execution_enabled', False)
        self.declare_parameter('px4_topic_prefix', '/fmu')
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('status_publish_rate_hz', 2.0)
        self.declare_parameter('prestream_duration_sec', 1.2)
        self.declare_parameter('command_retry_sec', 0.5)
        self.declare_parameter('telemetry_timeout_sec', 1.5)
        self.declare_parameter('mode_timeout_sec', 8.0)
        self.declare_parameter('step_timeout_sec', 8.0)
        self.declare_parameter(
            'vlm_decision_timeout_sec',
            90.0,
        )
        self.declare_parameter('step_distance_m', 1.0)
        self.declare_parameter('step_speed_m_s', 1.0)
        self.declare_parameter('position_tolerance_m', 0.15)
        self.declare_parameter('vertical_tolerance_m', 0.15)
        self.declare_parameter('velocity_tolerance_m_s', 0.15)
        self.declare_parameter('stable_time_sec', 0.5)
        self.declare_parameter('target_system', 8)
        self.declare_parameter('target_component', 1)
        self.declare_parameter('source_system', 1)
        self.declare_parameter('source_component', 1)

    def _read_parameters(self) -> None:
        value = lambda name: self.get_parameter(name).value

        self.execution_enabled = bool(
            value('execution_enabled')
        )
        self.px4_topic_prefix = str(
            value('px4_topic_prefix')
        ).rstrip('/')
        self.control_rate_hz = float(value('control_rate_hz'))
        self.status_publish_rate_hz = float(
            value('status_publish_rate_hz')
        )
        self.prestream_duration_sec = float(
            value('prestream_duration_sec')
        )
        self.command_retry_sec = float(
            value('command_retry_sec')
        )
        self.telemetry_timeout_sec = float(
            value('telemetry_timeout_sec')
        )
        self.mode_timeout_sec = float(
            value('mode_timeout_sec')
        )
        self.step_timeout_sec = float(
            value('step_timeout_sec')
        )
        self.vlm_decision_timeout_sec = float(
            value('vlm_decision_timeout_sec')
        )
        self.step_distance_m = float(
            value('step_distance_m')
        )
        self.step_speed_m_s = float(
            value('step_speed_m_s')
        )
        self.position_tolerance_m = float(
            value('position_tolerance_m')
        )
        self.vertical_tolerance_m = float(
            value('vertical_tolerance_m')
        )
        self.velocity_tolerance_m_s = float(
            value('velocity_tolerance_m_s')
        )
        self.stable_time_sec = float(
            value('stable_time_sec')
        )
        self.target_system = int(value('target_system'))
        self.target_component = int(value('target_component'))
        self.source_system = int(value('source_system'))
        self.source_component = int(value('source_component'))

    def _validate_parameters(self) -> None:
        positive = {
            'control_rate_hz': self.control_rate_hz,
            'status_publish_rate_hz': (
                self.status_publish_rate_hz
            ),
            'prestream_duration_sec': self.prestream_duration_sec,
            'command_retry_sec': self.command_retry_sec,
            'telemetry_timeout_sec': self.telemetry_timeout_sec,
            'mode_timeout_sec': self.mode_timeout_sec,
            'step_timeout_sec': self.step_timeout_sec,
            'vlm_decision_timeout_sec': (
                self.vlm_decision_timeout_sec
            ),
            'step_distance_m': self.step_distance_m,
            'step_speed_m_s': self.step_speed_m_s,
            'position_tolerance_m': self.position_tolerance_m,
            'vertical_tolerance_m': self.vertical_tolerance_m,
            'velocity_tolerance_m_s': (
                self.velocity_tolerance_m_s
            ),
            'stable_time_sec': self.stable_time_sec,
        }

        for name, number in positive.items():
            if number <= 0.0:
                raise ValueError(
                    f'{name} must be greater than zero.'
                )

    def _px4_topic(self, suffix: str) -> str:
        return f'{self.px4_topic_prefix}/{suffix}'

    def _versioned_px4_topic(
        self,
        suffix: str,
        message_type: type,
    ) -> str:
        version = int(
            getattr(message_type, 'MESSAGE_VERSION', 0)
        )
        version_suffix = f'_v{version}' if version > 0 else ''
        return self._px4_topic(
            f'{suffix}{version_suffix}'
        )

    def _now_us(self) -> int:
        return int(
            self.get_clock().now().nanoseconds / 1000
        )

    def _start_session_service(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if not self.execution_enabled:
            response.success = False
            response.message = (
                'VLM session start rejected: '
                'execution is disabled.'
            )
            return response

        if self.state != VlmControllerState.MISSION:
            response.success = False
            response.message = (
                'VLM session start rejected from state '
                f'{self.state.value}.'
            )
            return response

        if not self._telemetry_ready():
            response.success = False
            response.message = (
                'VLM session start rejected: '
                'telemetry is not ready.'
            )
            return response

        if not self._is_armed():
            response.success = False
            response.message = (
                'VLM session start rejected: '
                'vehicle is not armed.'
            )
            return response

        if not self._is_auto_mission():
            response.success = False
            response.message = (
                'VLM session start rejected: '
                'vehicle is not in AUTO.MISSION.'
            )
            return response

        self.last_failure_reason = None
        self.active_command = None
        self.step_plan = None
        self.hold_setpoint = None
        self.error_hold_setpoint = None
        self.step_started_at = None
        self.stable_cycles = 0

        self._transition(
            VlmControllerState.REQUEST_OFFBOARD,
            'VLM session accepted; requesting Offboard hold.',
        )

        response.success = True
        response.message = (
            'VLM session accepted. '
            'Wait for controller state WAITING_VLM.'
        )
        return response

    def _vehicle_status_callback(
        self,
        msg: VehicleStatus,
    ) -> None:
        self.vehicle_status = msg
        self.last_status_rx_at = time.monotonic()

    def _local_position_callback(
        self,
        msg: VehicleLocalPosition,
    ) -> None:
        self.local_position = msg
        self.last_position_rx_at = time.monotonic()

    def _command_ack_callback(
        self,
        msg: VehicleCommandAck,
    ) -> None:
        if msg.command != VehicleCommand.VEHICLE_CMD_DO_SET_MODE:
            return

        self.get_logger().info(
            'PX4 mode command ACK: '
            f'result={msg.result}'
        )

        non_terminal_results = {
            VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
            (
                VehicleCommandAck
                .VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED
            ),
            VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS,
        }

        if msg.result in non_terminal_results:
            return

        if self.state == VlmControllerState.REQUEST_OFFBOARD:
            self._fail_active_command(
                'offboard_mode_rejected'
            )
        elif self.state == VlmControllerState.REQUEST_MISSION:
            self._fail_active_command(
                'mission_mode_rejected'
            )

    def _vlm_result_callback(self, msg: String) -> None:
        try:
            command = parse_vlm_step_command(msg.data)
        except ValueError as exc:
            self.get_logger().warning(
                f'VLM command rejected: {exc}'
            )
            return

        cached = self.status_cache.get(command.command_id)
        if cached is not None:
            try:
                cached_move = json.loads(
                    cached
                ).get('suggested_move')
            except (
                json.JSONDecodeError,
                AttributeError,
            ):
                cached_move = None

            if cached_move != command.suggested_move:
                self._publish_failed_status(
                    command,
                    'command_id_conflict',
                    cache=False,
                )
                return

            response = String()
            response.data = cached
            self.step_status_pub.publish(response)
            self.get_logger().info(
                'Repeated command_id received; '
                'cached status was republished.'
            )
            return

        if (
            self.active_command is not None
            and command.command_id
            == self.active_command.command_id
        ):
            if (
                command.suggested_move
                != self.active_command.suggested_move
            ):
                self._fail_active_command(
                    'command_id_conflict'
                )
            else:
                self.get_logger().info(
                    'Repeated active command ignored.'
                )
            return

        if command.command_id <= self.last_command_id:
            self._publish_failed_status(
                command,
                'stale_command_id',
            )
            return

        if not self.execution_enabled:
            self._publish_failed_status(
                command,
                'execution_disabled',
            )
            return

        if command.suggested_move == 'end':
            self._accept_end_command(command)
        else:
            self._accept_movement_command(command)

    def _accept_movement_command(
        self,
        command: VlmStepCommand,
    ) -> None:
        if self.state == VlmControllerState.MISSION:
            self._publish_failed_status(
                command,
                'session_not_started',
            )
            return

        if self.state != VlmControllerState.WAITING_VLM:
            self._publish_failed_status(
                command,
                'controller_busy',
            )
            return

        if not self._telemetry_ready():
            self._publish_failed_status(
                command,
                'telemetry_not_ready',
            )
            return

        if not self._is_armed():
            self._publish_failed_status(
                command,
                'vehicle_not_armed',
            )
            return

        if not self._is_offboard():
            self._publish_failed_status(
                command,
                'offboard_not_active',
            )
            return

        position = self.local_position
        assert position is not None

        self.last_failure_reason = None
        self.active_command = command
        self.last_command_id = command.command_id
        self.stable_cycles = 0

        self.step_plan = calculate_step_plan(
            suggested_move=command.suggested_move,
            start_x=position.x,
            start_y=position.y,
            start_z=position.z,
            yaw=position.heading,
            distance_m=self.step_distance_m,
        )
        self.step_started_at = time.monotonic()
        self._transition(
            VlmControllerState.EXECUTING_STEP,
            'VLM step accepted from fixed Offboard hold.',
        )

    def _accept_end_command(
        self,
        command: VlmStepCommand,
    ) -> None:
        if self.state != VlmControllerState.WAITING_VLM:
            self._publish_failed_status(
                command,
                'end_requires_waiting_vlm_state',
            )
            return

        if not self._telemetry_ready():
            self._publish_failed_status(
                command,
                'telemetry_not_ready',
            )
            return

        if not self._is_armed():
            self._publish_failed_status(
                command,
                'vehicle_not_armed',
            )
            return

        if not self._is_offboard():
            self._publish_failed_status(
                command,
                'offboard_not_active',
            )
            return

        self.last_failure_reason = None
        self.active_command = command
        self.last_command_id = command.command_id
        self._transition(
            VlmControllerState.REQUEST_MISSION,
            'VLM avoidance completed; requesting Mission.',
        )

    def _control_tick(self) -> None:
        if not self.execution_enabled:
            return

        now = time.monotonic()

        if not self._telemetry_ready(now):
            self.heartbeat_started_at = None
            if self.state not in {
                VlmControllerState.MISSION,
                VlmControllerState.ERROR,
            }:
                self._fail_active_command(
                    'telemetry_timeout',
                    capture_current_hold=False,
                )
            return

        if self.heartbeat_started_at is None:
            self.heartbeat_started_at = now

        if (
            self.state not in {
                VlmControllerState.MISSION,
                VlmControllerState.ERROR,
            }
            and not self._is_armed()
        ):
            self._fail_active_command(
                'vehicle_disarmed',
                capture_current_hold=False,
            )
            return

        if (
            self.state in {
                VlmControllerState.WAITING_VLM,
                VlmControllerState.EXECUTING_STEP,
            }
            and not self._is_offboard()
        ):
            self._fail_active_command(
                'offboard_lost',
                capture_current_hold=False,
            )
            return

        if self.state == VlmControllerState.ERROR:
            if (
                self._is_offboard()
                and self.error_hold_setpoint is not None
            ):
                self._publish_offboard_control_mode()
                self._publish_error_hold_setpoint()
            return

        self._publish_offboard_control_mode()

        if self.state == VlmControllerState.MISSION:
            self._publish_current_hold_setpoint()

        elif self.state == VlmControllerState.REQUEST_OFFBOARD:
            self._run_request_offboard(now)

        elif self.state == VlmControllerState.WAITING_VLM:
            self._run_waiting_vlm(now)

        elif self.state == VlmControllerState.EXECUTING_STEP:
            self._run_executing_step(now)

        elif self.state == VlmControllerState.REQUEST_MISSION:
            self._run_request_mission(now)


    def _run_request_offboard(self, now: float) -> None:
        self._publish_step_start_hold()

        if self._is_offboard():
            position = self.local_position

            if position is None:
                self._fail_active_command(
                    'hold_start_unavailable'
                )
                return

            self.hold_setpoint = capture_hold_setpoint(
                x=position.x,
                y=position.y,
                z=position.z,
                yaw=position.heading,
            )
            self.step_plan = None
            self.step_started_at = None
            self.stable_cycles = 0
            self._transition(
                VlmControllerState.WAITING_VLM,
                'PX4 confirmed Offboard mode; '
                'captured fixed VLM hold setpoint.',
            )
            return

        if self._state_age(now) > self.mode_timeout_sec:
            self._fail_active_command(
                'offboard_mode_timeout'
            )
            return

        heartbeat_age = 0.0
        if self.heartbeat_started_at is not None:
            heartbeat_age = (
                now - self.heartbeat_started_at
            )

        if (
            heartbeat_age >= self.prestream_duration_sec
            and self._command_retry_due(now)
        ):
            self._send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                param1=1.0,
                param2=6.0,
            )

    def _run_waiting_vlm(self, now: float) -> None:
        self._publish_hold_setpoint()

        if (
            self._state_age(now)
            > self.vlm_decision_timeout_sec
        ):
            self._fail_active_command(
                'vlm_decision_timeout'
            )

    def _run_executing_step(self, now: float) -> None:
        if not self._is_armed():
            self._fail_active_command(
                'vehicle_disarmed',
                capture_current_hold=False,
            )
            return

        if not self._is_offboard():
            self._fail_active_command(
                'offboard_lost',
                capture_current_hold=False,
            )
            return

        if self.step_plan is None or self.step_started_at is None:
            self._fail_active_command(
                'step_plan_unavailable'
            )
            return

        if now - self.step_started_at > self.step_timeout_sec:
            self._fail_active_command(
                'step_timeout'
            )
            return

        reference = calculate_step_reference(
            plan=self.step_plan,
            elapsed_sec=now - self.step_started_at,
            speed_m_s=self.step_speed_m_s,
        )
        self._publish_trajectory_setpoint(
            x=reference.x,
            y=reference.y,
            z=reference.z,
            vx=reference.vx,
            vy=reference.vy,
            vz=reference.vz,
            yaw=reference.yaw,
        )

        position = self.local_position
        assert position is not None

        complete = (
            reference.finished
            and step_completion_condition(
                current_x=position.x,
                current_y=position.y,
                current_z=position.z,
                current_vx=position.vx,
                current_vy=position.vy,
                current_vz=position.vz,
                plan=self.step_plan,
                position_tolerance_m=(
                    self.position_tolerance_m
                ),
                vertical_tolerance_m=(
                    self.vertical_tolerance_m
                ),
                velocity_tolerance_m_s=(
                    self.velocity_tolerance_m_s
                ),
            )
        )

        if complete:
            self.stable_cycles += 1
        else:
            self.stable_cycles = 0

        required_cycles = max(
            1,
            int(
                math.ceil(
                    self.stable_time_sec
                    * self.control_rate_hz
                )
            ),
        )

        if self.stable_cycles >= required_cycles:
            command = self.active_command
            assert command is not None

            self._publish_status(
                command,
                status='completed',
            )
            self.hold_setpoint = capture_hold_setpoint(
                x=self.step_plan.target_x,
                y=self.step_plan.target_y,
                z=self.step_plan.target_z,
                yaw=self.step_plan.yaw,
            )
            self.active_command = None
            self._transition(
                VlmControllerState.WAITING_VLM,
                'VLM step completed; '
                'waiting for the next VLM decision.',
            )

    def _run_request_mission(self, now: float) -> None:
        self._publish_step_target_hold()

        if self._is_auto_mission():
            command = self.active_command
            assert command is not None

            self._publish_status(
                command,
                status='mission_resumed',
            )
            self.active_command = None
            self.step_plan = None
            self.hold_setpoint = None
            self.step_started_at = None
            self._transition(
                VlmControllerState.MISSION,
                'PX4 confirmed Mission mode.',
            )
            return

        if self._state_age(now) > self.mode_timeout_sec:
            self._fail_active_command(
                'mission_mode_timeout'
            )
            return

        if self._command_retry_due(now):
            self._send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                param1=1.0,
                param2=4.0,
                param3=4.0,
            )

    def _capture_current_error_hold(self) -> bool:
        position = getattr(
            self,
            'local_position',
            None,
        )

        if position is None:
            self.error_hold_setpoint = None
            return False

        if not (
            bool(getattr(position, 'xy_valid', False))
            and bool(getattr(position, 'z_valid', False))
            and bool(
                getattr(
                    position,
                    'heading_good_for_control',
                    False,
                )
            )
        ):
            self.error_hold_setpoint = None
            return False

        try:
            self.error_hold_setpoint = capture_hold_setpoint(
                x=position.x,
                y=position.y,
                z=position.z,
                yaw=position.heading,
            )
        except (TypeError, ValueError):
            self.error_hold_setpoint = None
            return False

        return True

    def _publish_error_hold_setpoint(self) -> None:
        if self.error_hold_setpoint is None:
            return

        self._publish_trajectory_setpoint(
            x=self.error_hold_setpoint.x,
            y=self.error_hold_setpoint.y,
            z=self.error_hold_setpoint.z,
            vx=0.0,
            vy=0.0,
            vz=0.0,
            yaw=self.error_hold_setpoint.yaw,
        )

    def _publish_hold_setpoint(self) -> None:
        if self.hold_setpoint is not None:
            self._publish_trajectory_setpoint(
                x=self.hold_setpoint.x,
                y=self.hold_setpoint.y,
                z=self.hold_setpoint.z,
                vx=0.0,
                vy=0.0,
                vz=0.0,
                yaw=self.hold_setpoint.yaw,
            )
            return

        self._publish_step_target_hold()

    def _publish_current_hold_setpoint(self) -> None:
        position = self.local_position
        if position is None:
            return

        self._publish_trajectory_setpoint(
            x=position.x,
            y=position.y,
            z=position.z,
            vx=0.0,
            vy=0.0,
            vz=0.0,
            yaw=position.heading,
        )

    def _publish_step_start_hold(self) -> None:
        if self.step_plan is None:
            self._publish_current_hold_setpoint()
            return

        self._publish_trajectory_setpoint(
            x=self.step_plan.start_x,
            y=self.step_plan.start_y,
            z=self.step_plan.start_z,
            vx=0.0,
            vy=0.0,
            vz=0.0,
            yaw=self.step_plan.yaw,
        )

    def _publish_step_target_hold(self) -> None:
        if self.step_plan is None:
            return

        self._publish_trajectory_setpoint(
            x=self.step_plan.target_x,
            y=self.step_plan.target_y,
            z=self.step_plan.target_z,
            vx=0.0,
            vy=0.0,
            vz=0.0,
            yaw=self.step_plan.yaw,
        )

    def _publish_offboard_control_mode(self) -> None:
        msg = OffboardControlMode()
        msg.timestamp = self._now_us()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False

        if hasattr(msg, 'thrust_and_torque'):
            msg.thrust_and_torque = False
        if hasattr(msg, 'direct_actuator'):
            msg.direct_actuator = False

        self.offboard_mode_pub.publish(msg)

    def _publish_trajectory_setpoint(
        self,
        *,
        x: float,
        y: float,
        z: float,
        vx: float,
        vy: float,
        vz: float,
        yaw: float,
    ) -> None:
        nan = float('nan')

        msg = TrajectorySetpoint()
        msg.timestamp = self._now_us()
        msg.position = [
            float(x),
            float(y),
            float(z),
        ]
        msg.velocity = [
            float(vx),
            float(vy),
            float(vz),
        ]
        msg.acceleration = [nan, nan, nan]
        msg.jerk = [nan, nan, nan]
        msg.yaw = float(yaw)
        msg.yawspeed = nan

        self.trajectory_pub.publish(msg)

    def _send_vehicle_command(
        self,
        command: int,
        param1: float = 0.0,
        param2: float = 0.0,
        param3: float = 0.0,
    ) -> None:
        msg = VehicleCommand()
        msg.timestamp = self._now_us()
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.param3 = float(param3)
        msg.command = int(command)
        msg.target_system = self.target_system
        msg.target_component = self.target_component
        msg.source_system = self.source_system
        msg.source_component = self.source_component
        msg.from_external = True

        self.vehicle_command_pub.publish(msg)
        self.last_vehicle_command_at = time.monotonic()

    def _build_controller_status_payload(
        self,
    ) -> dict[str, object]:
        telemetry_ready = self._telemetry_ready()

        active_command = None
        if self.active_command is not None:
            active_command = {
                'command_id': self.active_command.command_id,
                'suggested_move': (
                    self.active_command.suggested_move
                ),
            }

        current_position = None
        if (
            telemetry_ready
            and self.local_position is not None
        ):
            current_position = {
                'x': float(self.local_position.x),
                'y': float(self.local_position.y),
                'z': float(self.local_position.z),
                'vx': float(self.local_position.vx),
                'vy': float(self.local_position.vy),
                'vz': float(self.local_position.vz),
                'heading': float(
                    self.local_position.heading
                ),
            }

        step_target = None
        if self.step_plan is not None:
            step_target = {
                'x': float(self.step_plan.target_x),
                'y': float(self.step_plan.target_y),
                'z': float(self.step_plan.target_z),
                'yaw': float(self.step_plan.yaw),
            }

        effective_hold_setpoint = self.hold_setpoint
        if self.state == VlmControllerState.ERROR:
            effective_hold_setpoint = (
                self.error_hold_setpoint
            )

        hold_target = None
        if effective_hold_setpoint is not None:
            hold_target = {
                'x': float(effective_hold_setpoint.x),
                'y': float(effective_hold_setpoint.y),
                'z': float(effective_hold_setpoint.z),
                'yaw': float(effective_hold_setpoint.yaw),
            }

        nav_state = None
        if self.vehicle_status is not None:
            nav_state = int(
                self.vehicle_status.nav_state
            )

        return {
            'timestamp_us': self._now_us(),
            'state': self.state.value,
            'ready_for_vlm': (
                self.state == VlmControllerState.WAITING_VLM
                and telemetry_ready
                and self._is_armed()
                and self._is_offboard()
            ),
            'execution_enabled': self.execution_enabled,
            'telemetry_ready': telemetry_ready,
            'armed': self._is_armed(),
            'nav_state': nav_state,
            'offboard': self._is_offboard(),
            'auto_mission': self._is_auto_mission(),
            'active_command': active_command,
            'last_command_id': self.last_command_id,
            'current_position': current_position,
            'step_target': step_target,
            'hold_target': hold_target,
            'last_failure_reason': (
                self.last_failure_reason
            ),
        }

    def _publish_controller_status(self) -> None:
        msg = String()
        msg.data = json.dumps(
            self._build_controller_status_payload(),
            separators=(',', ':'),
            allow_nan=False,
        )
        self.controller_status_pub.publish(msg)

    def _publish_status(
        self,
        command: VlmStepCommand,
        *,
        status: str,
        reason: Optional[str] = None,
    ) -> None:
        text = build_vlm_step_status(
            command_id=command.command_id,
            suggested_move=command.suggested_move,
            status=status,
            reason=reason,
        )

        msg = String()
        msg.data = text
        self.step_status_pub.publish(msg)

        self.status_cache[command.command_id] = text
        self.last_command_id = max(
            self.last_command_id,
            command.command_id,
        )

        while len(self.status_cache) > 32:
            oldest = min(self.status_cache)
            del self.status_cache[oldest]

    def _publish_failed_status(
        self,
        command: VlmStepCommand,
        reason: str,
        *,
        cache: bool = True,
    ) -> None:
        self.last_failure_reason = reason

        if cache:
            self._publish_status(
                command,
                status='failed',
                reason=reason,
            )
        else:
            text = build_vlm_step_status(
                command_id=command.command_id,
                suggested_move=command.suggested_move,
                status='failed',
                reason=reason,
            )
            msg = String()
            msg.data = text
            self.step_status_pub.publish(msg)

        self.get_logger().warning(
            'VLM command failed: '
            f'id={command.command_id}, '
            f'move={command.suggested_move}, '
            f'reason={reason}'
        )

    def _fail_active_command(
        self,
        reason: str,
        *,
        capture_current_hold: bool = True,
    ) -> None:
        self.last_failure_reason = reason
        self.error_hold_setpoint = None

        if capture_current_hold:
            self._capture_current_error_hold()

        if self.active_command is not None:
            self._publish_failed_status(
                self.active_command,
                reason,
            )
            self.active_command = None

        self._transition(
            VlmControllerState.ERROR,
            f'VLM controller error: {reason}',
        )

    def _telemetry_ready(
        self,
        now: Optional[float] = None,
    ) -> bool:
        if now is None:
            now = time.monotonic()

        if (
            self.vehicle_status is None
            or self.local_position is None
            or self.last_status_rx_at is None
            or self.last_position_rx_at is None
        ):
            return False

        if (
            now - self.last_status_rx_at
            > self.telemetry_timeout_sec
            or now - self.last_position_rx_at
            > self.telemetry_timeout_sec
        ):
            return False

        position = self.local_position

        if not (
            position.xy_valid
            and position.z_valid
            and position.v_xy_valid
            and position.v_z_valid
            and position.heading_good_for_control
        ):
            return False

        return all(
            math.isfinite(float(value))
            for value in (
                position.x,
                position.y,
                position.z,
                position.vx,
                position.vy,
                position.vz,
                position.heading,
            )
        )

    def _is_armed(self) -> bool:
        return (
            self.vehicle_status is not None
            and self.vehicle_status.arming_state
            == VehicleStatus.ARMING_STATE_ARMED
        )

    def _is_offboard(self) -> bool:
        return (
            self.vehicle_status is not None
            and self.vehicle_status.nav_state
            == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )

    def _is_auto_mission(self) -> bool:
        return (
            self.vehicle_status is not None
            and self.vehicle_status.nav_state
            == VehicleStatus.NAVIGATION_STATE_AUTO_MISSION
        )

    def _command_retry_due(self, now: float) -> bool:
        return (
            now - self.last_vehicle_command_at
            >= self.command_retry_sec
        )

    def _state_age(
        self,
        now: Optional[float] = None,
    ) -> float:
        if now is None:
            now = time.monotonic()
        return now - self.state_entered_at

    def _transition(
        self,
        new_state: VlmControllerState,
        reason: str,
    ) -> None:
        old_state = self.state
        self.state = new_state
        self.state_entered_at = time.monotonic()

        self.get_logger().info(
            f'State: {old_state.value} -> '
            f'{new_state.value}: {reason}'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VlmStepController()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
