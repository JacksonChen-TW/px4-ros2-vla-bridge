#!/usr/bin/env python3
"""Phase 1 PX4 Offboard bridge: connect, arm, take off, hover, and land."""

from __future__ import annotations

import json
import math
import time
from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import String
from std_srvs.srv import Trigger

from px4_vla_bridge.phase1_state import Phase1State, StabilityGate
from px4_vla_bridge.start_gate import StartGateInput, evaluate_start_gate
from px4_vla_bridge.waypoint import (
    WaypointSample,
    WaypointTarget,
    calculate_forward_waypoint,
    waypoint_arrival_condition,
)


class PX4VLAPhase1Bridge(Node):
    """Minimum safe PX4 Offboard flight flow for SITL validation."""

    ACTIVE_OFFBOARD_STATES = {
        Phase1State.PRESTREAM,
        Phase1State.REQUEST_OFFBOARD,
        Phase1State.REQUEST_ARM,
        Phase1State.ARMED_TEST,
        Phase1State.TAKEOFF,
        Phase1State.HOVER,
        Phase1State.MOVE_TO_POINT,
        Phase1State.HOVER_AT_POINT,
    }

    PILOT_TAKEOVER_STATES = {
        VehicleStatus.NAVIGATION_STATE_MANUAL,
        VehicleStatus.NAVIGATION_STATE_ALTCTL,
        VehicleStatus.NAVIGATION_STATE_POSCTL,
        VehicleStatus.NAVIGATION_STATE_ACRO,
        VehicleStatus.NAVIGATION_STATE_STAB,
    }

    ARM_TEST_HOLD_SEC = 3.0

    def __init__(self) -> None:
        super().__init__('px4_vla_phase1')

        self._declare_parameters()
        self._read_parameters()
        self._validate_parameters()

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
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

        self.create_subscription(
            VehicleStatus,
            self._versioned_px4_topic(
                'out/vehicle_status', VehicleStatus
            ),
            self._vehicle_status_callback,
            px4_qos,
        )
        self.create_subscription(
            VehicleLocalPosition,
            self._versioned_px4_topic(
                'out/vehicle_local_position', VehicleLocalPosition
            ),
            self._local_position_callback,
            px4_qos,
        )
        self.create_subscription(
            VehicleLandDetected,
            self._versioned_px4_topic(
                'out/vehicle_land_detected', VehicleLandDetected
            ),
            self._land_detected_callback,
            px4_qos,
        )
        self.create_subscription(
            VehicleCommandAck,
            self._versioned_px4_topic(
                'out/vehicle_command_ack', VehicleCommandAck
            ),
            self._command_ack_callback,
            px4_qos,
        )

        self.state_pub = self.create_publisher(
            String, '/px4_vla/phase1/state', state_qos
        )
        self.status_pub = self.create_publisher(
            String, '/px4_vla/phase1/status', state_qos
        )

        self.create_service(Trigger, '~/start', self._start_service)
        self.create_service(
            Trigger, '~/check_start', self._check_start_service
        )
        self.create_service(Trigger, '~/arm_test', self._arm_test_service)
        self.create_service(Trigger, '~/land', self._land_service)
        self.create_service(Trigger, '~/reset', self._reset_service)

        self.state = Phase1State.WAITING_PX4
        self.arm_test_mode = False
        self.state_reason = 'Waiting for PX4 status and a valid local position.'
        self.state_entered_at = time.monotonic()

        self.vehicle_status: Optional[VehicleStatus] = None
        self.local_position: Optional[VehicleLocalPosition] = None
        self.land_detected: Optional[VehicleLandDetected] = None

        self.last_status_rx_at: Optional[float] = None
        self.last_position_rx_at: Optional[float] = None
        self.last_land_rx_at: Optional[float] = None

        self.origin_x: Optional[float] = None
        self.origin_y: Optional[float] = None
        self.origin_z: Optional[float] = None

        self.target_x: Optional[float] = None
        self.target_y: Optional[float] = None
        self.target_z: Optional[float] = None
        self.target_yaw = 0.0

        self.setpoint_x: Optional[float] = None
        self.setpoint_y: Optional[float] = None

        self.prestream_cycles = 0
        self.last_command_sent_at = 0.0
        self.last_status_publish_at = 0.0
        self.hover_started_at: Optional[float] = None
        self.landed_since: Optional[float] = None

        takeoff_stable_cycles = max(
            1,
            int(
                math.ceil(
                    self.hover_stable_time_sec * self.control_rate_hz
                )
            ),
        )
        self.takeoff_stability = StabilityGate(takeoff_stable_cycles)

        waypoint_stable_cycles = max(
            1,
            int(
                math.ceil(
                    self.move_stable_time_sec * self.control_rate_hz
                )
            ),
        )
        self.waypoint_stability = StabilityGate(
            waypoint_stable_cycles
        )

        finished_stable_cycles = max(
            1,
            int(
                math.ceil(
                    self.finished_to_ready_delay_sec
                    * self.control_rate_hz
                )
            ),
        )
        self.finished_ready_stability = StabilityGate(
            finished_stable_cycles
        )

        self.control_timer = self.create_timer(
            1.0 / self.control_rate_hz,
            self._control_tick,
        )

        self._publish_state()
        self.get_logger().info(
            'Phase 1 bridge started. Waiting for PX4 telemetry.'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('px4_topic_prefix', '/fmu')
        self.declare_parameter('takeoff_height_m', 1.0)
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('prestream_duration_sec', 2.0)
        self.declare_parameter('command_retry_sec', 1.0)
        self.declare_parameter('telemetry_timeout_sec', 1.5)
        self.declare_parameter('land_telemetry_timeout_sec', 3.0)
        self.declare_parameter('offboard_timeout_sec', 12.0)
        self.declare_parameter('arm_timeout_sec', 12.0)
        self.declare_parameter('disarm_timeout_sec', 8.0)
        self.declare_parameter('takeoff_timeout_sec', 35.0)
        self.declare_parameter('landing_timeout_sec', 60.0)
        self.declare_parameter('reset_hold_timeout_sec', 8.0)
        self.declare_parameter('finished_to_ready_delay_sec', 3.0)
        self.declare_parameter('altitude_tolerance_m', 0.25)
        self.declare_parameter('vertical_speed_tolerance_mps', 0.30)
        self.declare_parameter('hover_stable_time_sec', 1.5)

        self.declare_parameter('initial_hover_sec', 2.0)
        self.declare_parameter('move_forward_m', 3.0)
        self.declare_parameter('move_timeout_sec', 30.0)
        self.declare_parameter('horizontal_tolerance_m', 0.30)
        self.declare_parameter('move_vertical_tolerance_m', 0.30)
        self.declare_parameter(
            'horizontal_speed_tolerance_mps',
            0.40,
        )
        self.declare_parameter('move_stable_time_sec', 1.5)
        self.declare_parameter('hover_at_point_sec', 3.0)
        self.declare_parameter('max_horizontal_distance_m', 5.0)

        self.declare_parameter('auto_start', False)
        self.declare_parameter('auto_land_after_sec', 3.0)
        self.declare_parameter('auto_disarm_after_landing', True)
        self.declare_parameter('auto_disarm_delay_sec', 3.0)
        self.declare_parameter('target_system', 8)
        self.declare_parameter('target_component', 1)
        self.declare_parameter('source_system', 1)
        self.declare_parameter('source_component', 1)

    def _read_parameters(self) -> None:
        value = lambda name: self.get_parameter(name).value
        self.px4_topic_prefix = str(value('px4_topic_prefix')).rstrip('/')
        self.takeoff_height_m = float(value('takeoff_height_m'))
        self.control_rate_hz = float(value('control_rate_hz'))
        self.prestream_duration_sec = float(value('prestream_duration_sec'))
        self.command_retry_sec = float(value('command_retry_sec'))
        self.telemetry_timeout_sec = float(value('telemetry_timeout_sec'))
        self.land_telemetry_timeout_sec = float(
            value('land_telemetry_timeout_sec')
        )
        self.offboard_timeout_sec = float(value('offboard_timeout_sec'))
        self.arm_timeout_sec = float(value('arm_timeout_sec'))
        self.disarm_timeout_sec = float(value('disarm_timeout_sec'))
        self.takeoff_timeout_sec = float(value('takeoff_timeout_sec'))
        self.landing_timeout_sec = float(value('landing_timeout_sec'))
        self.reset_hold_timeout_sec = float(value('reset_hold_timeout_sec'))
        self.finished_to_ready_delay_sec = float(
            value('finished_to_ready_delay_sec')
        )
        self.altitude_tolerance_m = float(value('altitude_tolerance_m'))
        self.vertical_speed_tolerance_mps = float(
            value('vertical_speed_tolerance_mps')
        )
        self.hover_stable_time_sec = float(value('hover_stable_time_sec'))

        self.initial_hover_sec = float(value('initial_hover_sec'))
        self.move_forward_m = float(value('move_forward_m'))
        self.move_timeout_sec = float(value('move_timeout_sec'))
        self.horizontal_tolerance_m = float(
            value('horizontal_tolerance_m')
        )
        self.move_vertical_tolerance_m = float(
            value('move_vertical_tolerance_m')
        )
        self.horizontal_speed_tolerance_mps = float(
            value('horizontal_speed_tolerance_mps')
        )
        self.move_stable_time_sec = float(
            value('move_stable_time_sec')
        )
        self.hover_at_point_sec = float(value('hover_at_point_sec'))
        self.max_horizontal_distance_m = float(
            value('max_horizontal_distance_m')
        )

        self.auto_start = bool(value('auto_start'))
        self.auto_land_after_sec = float(value('auto_land_after_sec'))
        self.auto_disarm_after_landing = bool(
            value('auto_disarm_after_landing')
        )
        self.auto_disarm_delay_sec = float(value('auto_disarm_delay_sec'))
        self.target_system = int(value('target_system'))
        self.target_component = int(value('target_component'))
        self.source_system = int(value('source_system'))
        self.source_component = int(value('source_component'))

    def _validate_parameters(self) -> None:
        positive = {
            'takeoff_height_m': self.takeoff_height_m,
            'control_rate_hz': self.control_rate_hz,
            'prestream_duration_sec': self.prestream_duration_sec,
            'command_retry_sec': self.command_retry_sec,
            'telemetry_timeout_sec': self.telemetry_timeout_sec,
            'land_telemetry_timeout_sec': self.land_telemetry_timeout_sec,
            'offboard_timeout_sec': self.offboard_timeout_sec,
            'arm_timeout_sec': self.arm_timeout_sec,
            'disarm_timeout_sec': self.disarm_timeout_sec,
            'takeoff_timeout_sec': self.takeoff_timeout_sec,
            'landing_timeout_sec': self.landing_timeout_sec,
            'reset_hold_timeout_sec': self.reset_hold_timeout_sec,
            'finished_to_ready_delay_sec': (
                self.finished_to_ready_delay_sec
            ),
            'altitude_tolerance_m': self.altitude_tolerance_m,
            'vertical_speed_tolerance_mps': self.vertical_speed_tolerance_mps,
            'hover_stable_time_sec': self.hover_stable_time_sec,
            'initial_hover_sec': self.initial_hover_sec,
            'move_forward_m': self.move_forward_m,
            'move_timeout_sec': self.move_timeout_sec,
            'horizontal_tolerance_m': self.horizontal_tolerance_m,
            'move_vertical_tolerance_m': (
                self.move_vertical_tolerance_m
            ),
            'horizontal_speed_tolerance_mps': (
                self.horizontal_speed_tolerance_mps
            ),
            'move_stable_time_sec': self.move_stable_time_sec,
            'hover_at_point_sec': self.hover_at_point_sec,
            'max_horizontal_distance_m': (
                self.max_horizontal_distance_m
            ),
        }
        for name, number in positive.items():
            if number <= 0.0:
                raise ValueError(f'{name} must be greater than zero')

        if self.move_forward_m > self.max_horizontal_distance_m:
            raise ValueError(
                'move_forward_m must not exceed '
                'max_horizontal_distance_m'
            )

    def _px4_topic(self, suffix: str) -> str:
        return f'{self.px4_topic_prefix}/{suffix}'

    def _versioned_px4_topic(
        self,
        suffix: str,
        message_type: type,
    ) -> str:
        version = int(getattr(message_type, 'MESSAGE_VERSION', 0))
        version_suffix = f'_v{version}' if version > 0 else ''
        return self._px4_topic(f'{suffix}{version_suffix}')

    def _now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def _vehicle_status_callback(self, msg: VehicleStatus) -> None:
        self.vehicle_status = msg
        self.last_status_rx_at = time.monotonic()

    def _local_position_callback(self, msg: VehicleLocalPosition) -> None:
        self.local_position = msg
        self.last_position_rx_at = time.monotonic()

    def _land_detected_callback(self, msg: VehicleLandDetected) -> None:
        self.land_detected = msg
        self.last_land_rx_at = time.monotonic()
        if msg.landed:
            if self.landed_since is None:
                self.landed_since = time.monotonic()
        else:
            self.landed_since = None

    def _command_ack_callback(self, msg: VehicleCommandAck) -> None:
        if msg.command not in {
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            VehicleCommand.VEHICLE_CMD_NAV_LAND,
        }:
            return
        self.get_logger().info(
            f'PX4 command ACK: command={msg.command}, result={msg.result}'
        )

    def _check_start_service(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self.state != Phase1State.READY:
            response.success = False
            response.message = (
                f'Start prerequisites not satisfied: '
                f'bridge state is {self.state.value}.'
            )
            return response

        if self._is_armed():
            response.success = False
            response.message = (
                'Start prerequisites not satisfied: PX4 is already armed.'
            )
            return response

        flight_ready_error = self._flight_ready_error()
        if flight_ready_error is not None:
            response.success = False
            response.message = (
                f'Start prerequisites not satisfied: '
                f'{flight_ready_error}'
            )
            return response

        response.success = True
        response.message = (
            'Bridge start prerequisites are satisfied. '
            'PX4 will make the final mode and arming decision.'
        )
        return response

    def _start_service(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self.state != Phase1State.READY:
            response.success = False
            response.message = (
                f'Cannot start from state {self.state.value}. '
                'Wait for READY or call reset after landing.'
            )
            return response

        if self._is_armed():
            response.success = False
            response.message = 'Start rejected because PX4 is already armed.'
            return response

        flight_ready_error = self._flight_ready_error()
        if flight_ready_error is not None:
            response.success = False
            response.message = f'Start rejected: {flight_ready_error}'
            return response

        self.arm_test_mode = False
        self._begin_flight()
        response.success = True
        response.message = 'Phase 1 flight sequence started.'
        return response


    def _arm_test_service(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self.state != Phase1State.READY:
            response.success = False
            response.message = (
                f'Cannot arm-test from state {self.state.value}. '
                'Wait for READY.'
            )
            return response

        if self._is_armed():
            response.success = False
            response.message = 'Arm test rejected because PX4 is already armed.'
            return response

        if not self._is_landed():
            response.success = False
            response.message = 'Arm test rejected because PX4 is not landed.'
            return response

        if not self._is_at_rest():
            response.success = False
            response.message = 'Arm test rejected because PX4 is not at rest.'
            return response

        if self.vehicle_status is None:
            response.success = False
            response.message = 'Arm test rejected: PX4 status is unavailable.'
            return response

        if self.vehicle_status.failsafe:
            response.success = False
            response.message = 'Arm test rejected because PX4 failsafe is active.'
            return response

        if (
            hasattr(self.vehicle_status, 'pre_flight_checks_pass')
            and not self.vehicle_status.pre_flight_checks_pass
        ):
            response.success = False
            response.message = (
                'Arm test rejected: PX4 pre-flight checks have not passed.'
            )
            return response

        self.arm_test_mode = True
        self._begin_flight()
        response.success = True
        response.message = (
            'No-prop arm test started: '
            'Offboard -> Arm -> Hold -> Disarm.'
        )
        return response

    def _land_service(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self.state in {
            Phase1State.WAITING_PX4,
            Phase1State.READY,
            Phase1State.FINISHED,
        }:
            response.success = False
            response.message = f'No active flight in {self.state.value}.'
            return response

        if self.state == Phase1State.ERROR:
            response.success = True
            response.message = (
                'ERROR failsafe is already handling landing or disarm.'
            )
            return response

        if self.state == Phase1State.MANUAL_TAKEOVER:
            response.success = False
            response.message = (
                'Land request rejected because the RC pilot has control.'
            )
            return response

        if self.state == Phase1State.LANDING:
            response.success = True
            response.message = 'Landing is already in progress.'
            return response

        if not self._is_armed():
            self._clear_flight_plan()
            self._transition(
                Phase1State.READY,
                'Flight sequence cancelled before arming.',
            )
            response.success = True
            response.message = 'Sequence cancelled; vehicle was not armed.'
            return response

        self._capture_current_horizontal_hold()
        self._transition(Phase1State.LANDING, 'Land requested by ROS service.')
        response.success = True
        response.message = 'PX4 land mode requested.'
        return response

    def _reset_service(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self._is_armed():
            response.success = False
            response.message = 'Reset rejected while the vehicle is armed.'
            return response

        self._clear_flight_plan()

        if not self._telemetry_ready():
            self._transition(
                Phase1State.WAITING_PX4,
                'Reset completed; waiting for PX4 telemetry.',
            )
            response.success = True
            response.message = 'State reset; waiting for PX4 telemetry.'
            return response

        if self._is_offboard():
            self._transition(
                Phase1State.RESETTING_HOLD,
                'Reset requested; switching PX4 from Offboard to Hold.',
            )
            response.success = True
            response.message = 'Reset accepted; switching PX4 to Hold.'
            return response

        self._transition(
            Phase1State.READY,
            'Reset completed; PX4 is not in Offboard mode.',
        )
        response.success = True
        response.message = 'Phase 1 state machine reset.'
        return response

    def _begin_flight(self) -> None:
        assert self.local_position is not None
        self.origin_x = float(self.local_position.x)
        self.origin_y = float(self.local_position.y)
        self.origin_z = float(self.local_position.z)

        heading = float(self.local_position.heading)
        self.target_yaw = heading if math.isfinite(heading) else 0.0

        waypoint = calculate_forward_waypoint(
            origin_x=self.origin_x,
            origin_y=self.origin_y,
            origin_z=self.origin_z,
            yaw_rad=self.target_yaw,
            forward_distance_m=self.move_forward_m,
            takeoff_height_m=self.takeoff_height_m,
            max_horizontal_distance_m=(
                self.max_horizontal_distance_m
            ),
        )
        self.target_x = waypoint.x
        self.target_y = waypoint.y
        self.target_z = waypoint.z

        self.setpoint_x = self.origin_x
        self.setpoint_y = self.origin_y

        self.prestream_cycles = 0
        self.takeoff_stability.reset()
        self.waypoint_stability.reset()
        self.hover_started_at = None
        self.last_command_sent_at = 0.0
        self._transition(
            Phase1State.PRESTREAM,
            (
                'Captured local origin and started Offboard heartbeat '
                'pre-stream.'
            ),
        )

    def _clear_flight_plan(self) -> None:
        self.origin_x = None
        self.origin_y = None
        self.origin_z = None

        self.target_x = None
        self.target_y = None
        self.target_z = None
        self.setpoint_x = None
        self.setpoint_y = None

        self.hover_started_at = None
        self.prestream_cycles = 0
        self.takeoff_stability.reset()
        self.waypoint_stability.reset()
        self.finished_ready_stability.reset()
        self.last_command_sent_at = 0.0
        self.arm_test_mode = False

    def _control_tick(self) -> None:
        now = time.monotonic()

        if self.state == Phase1State.WAITING_PX4:
            if self._telemetry_ready():
                self._transition(
                    Phase1State.READY,
                    'PX4 telemetry and local NED position are valid.',
                )

        elif self.state == Phase1State.READY:
            if not self._telemetry_ready():
                self._transition(
                    Phase1State.WAITING_PX4,
                    'PX4 telemetry became unavailable.',
                )
            elif self.auto_start:
                self.auto_start = False
                self._begin_flight()

        elif self.state == Phase1State.RESETTING_HOLD:
            self._run_resetting_hold(now)

        elif self.state == Phase1State.REQUEST_HOLD_DISARM:
            self._run_request_hold_disarm(now)

        elif self.state == Phase1State.REQUEST_DISARM:
            if self._telemetry_stale(now):
                self._enter_error(
                    'PX4 telemetry timeout while requesting disarm.'
                )
            else:
                self._run_active_state(now)

        elif self.state in self.ACTIVE_OFFBOARD_STATES:
            if self._telemetry_stale(now):
                self._enter_error('PX4 telemetry timeout during active flight.')
            else:
                self._publish_offboard_control_mode()
                self._publish_position_setpoint()
                self._run_active_state(now)

        elif self.state == Phase1State.MANUAL_TAKEOVER:
            self._run_manual_takeover()

        elif self.state == Phase1State.LANDING:
            self._run_landing(now)

        elif self.state == Phase1State.FINISHED:
            self._run_finished(now)

        elif self.state == Phase1State.ERROR:
            self._run_error_failsafe(now)

        if now - self.last_status_publish_at >= 0.5:
            self._publish_status()
            self.last_status_publish_at = now

    def _run_resetting_hold(self, now: float) -> None:
        if self._is_armed():
            self._enter_error(
                'Vehicle became armed while resetting to Hold.'
            )
            return

        if self._telemetry_stale(now):
            self._transition(
                Phase1State.WAITING_PX4,
                'PX4 telemetry was lost while resetting to Hold.',
            )
            return

        if not self._is_offboard():
            self._transition(
                Phase1State.READY,
                'Reset completed; PX4 confirmed it left Offboard mode.',
            )
            return

        if self._state_age(now) > self.reset_hold_timeout_sec:
            self._enter_error(
                'Timed out while switching PX4 to Hold during reset.'
            )
            return

        if self._command_retry_due(now):
            self._send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                param1=1.0,
                param2=4.0,
                param3=3.0,
            )
            self.get_logger().info(
                'Hold mode command sent during reset.'
            )

    def _run_request_hold_disarm(self, now: float) -> None:
        if not self._is_armed():
            self._clear_flight_plan()
            self._transition(
                Phase1State.READY,
                'PX4 disarmed while switching from Offboard to Hold.',
            )
            return

        if self._telemetry_stale(now):
            self._enter_error(
                'PX4 telemetry timeout while switching to Hold before disarm.'
            )
            return

        if self._state_age(now) > self.reset_hold_timeout_sec:
            self._enter_error(
                'Timed out while switching PX4 to Hold before disarm.'
            )
            return

        if self._is_offboard():
            if self._command_retry_due(now):
                self._send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                    param1=1.0,
                    param2=4.0,
                    param3=3.0,
                )
                self.get_logger().info(
                    'Hold mode command sent before arm-test disarm.'
                )
            return

        if self._is_landed() and self._is_at_rest():
            self._transition(
                Phase1State.REQUEST_DISARM,
                'PX4 confirmed Hold, landed, and at rest; requesting disarm.',
            )
            return

        self.get_logger().info(
            'Waiting for PX4 landed and at-rest confirmation before disarm.',
            throttle_duration_sec=1.0,
        )

    def _run_active_state(self, now: float) -> None:
        if self.state == Phase1State.PRESTREAM:
            self.prestream_cycles += 1
            needed = int(
                math.ceil(
                    self.prestream_duration_sec * self.control_rate_hz
                )
            )
            if self.prestream_cycles >= needed:
                self._transition(
                    Phase1State.REQUEST_OFFBOARD,
                    'Offboard heartbeat pre-stream completed.',
                )

        elif self.state == Phase1State.REQUEST_OFFBOARD:
            if self._is_offboard():
                self._transition(
                    Phase1State.REQUEST_ARM,
                    'PX4 confirmed Offboard mode.',
                )
            elif self._state_age(now) > self.offboard_timeout_sec:
                self._enter_error('Timed out while requesting Offboard mode.')
            elif self._command_retry_due(now):
                self._send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                    param1=1.0,
                    param2=6.0,
                )
                self.get_logger().info('Offboard mode command sent.')

        elif self.state == Phase1State.REQUEST_ARM:
            if not self._is_offboard():
                self._transition(
                    Phase1State.REQUEST_OFFBOARD,
                    'Offboard mode was lost before arming; requesting again.',
                )
            elif self._is_armed():
                if self.arm_test_mode:
                    self._transition(
                        Phase1State.ARMED_TEST,
                        'PX4 confirmed armed; starting no-prop hold test.',
                    )
                else:
                    self._transition(
                        Phase1State.TAKEOFF,
                        'PX4 confirmed armed; climbing to target altitude.',
                    )
            elif self._state_age(now) > self.arm_timeout_sec:
                self._enter_error('Timed out while requesting arm.')
            elif self._command_retry_due(now):
                self._send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    param1=1.0,
                )
                self.get_logger().info('Arm command sent.')


        elif self.state == Phase1State.ARMED_TEST:
            if not self._is_armed():
                was_offboard = self._is_offboard()
                self._clear_flight_plan()
                if was_offboard:
                    self._transition(
                        Phase1State.RESETTING_HOLD,
                        'PX4 disarmed during arm test; returning to Hold.',
                    )
                else:
                    self._transition(
                        Phase1State.READY,
                        'PX4 disarmed during arm test.',
                    )

            elif not self._is_offboard():
                self._transition(
                    Phase1State.REQUEST_HOLD_DISARM,
                    'Offboard was lost during arm test; '
                    'waiting for landed state before disarm.',
                )

            elif self._state_age(now) >= self.ARM_TEST_HOLD_SEC:
                self._transition(
                    Phase1State.REQUEST_HOLD_DISARM,
                    'No-prop armed hold completed; '
                    'switching PX4 to Hold before disarm.',
                )

        elif self.state == Phase1State.REQUEST_DISARM:
            if not self._is_armed():
                was_offboard = self._is_offboard()
                self._clear_flight_plan()

                if was_offboard:
                    self._transition(
                        Phase1State.RESETTING_HOLD,
                        'Arm test completed; switching PX4 to Hold.',
                    )
                else:
                    self._transition(
                        Phase1State.READY,
                        'Arm test completed; PX4 confirmed disarmed.',
                    )

            elif self._state_age(now) > self.disarm_timeout_sec:
                self._enter_error(
                    'Timed out while requesting disarm; '
                    'manual disarm may be required.'
                )

            elif self._command_retry_due(now):
                self._send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    param1=0.0,
                )
                self.get_logger().warn(
                    'No-prop arm-test disarm command sent.'
                )

        elif self.state == Phase1State.TAKEOFF:
            if not self._is_armed():
                self._enter_error('Vehicle disarmed unexpectedly during takeoff.')
            elif not self._is_offboard():
                self._handle_offboard_exit('takeoff')
            elif self._state_age(now) > self.takeoff_timeout_sec:
                self._enter_error('Takeoff altitude was not reached in time.')
            elif self._takeoff_is_stable():
                self.hover_started_at = now
                self._transition(
                    Phase1State.HOVER,
                    'Target altitude reached and vertical speed is stable.',
                )

        elif self.state == Phase1State.HOVER:
            if not self._is_armed():
                self._enter_error(
                    'Vehicle disarmed unexpectedly while hovering.'
                )
            elif not self._is_offboard():
                self._handle_offboard_exit('initial hover')
            elif (
                self.hover_started_at is not None
                and now - self.hover_started_at
                >= self.initial_hover_sec
            ):
                self.setpoint_x = self.target_x
                self.setpoint_y = self.target_y
                self.waypoint_stability.reset()
                self._transition(
                    Phase1State.MOVE_TO_POINT,
                    (
                        'Initial hover completed; moving to the '
                        'forward waypoint.'
                    ),
                )

        elif self.state == Phase1State.MOVE_TO_POINT:
            if not self._is_armed():
                self._enter_error(
                    'Vehicle disarmed unexpectedly while moving.'
                )
            elif not self._is_offboard():
                self._handle_offboard_exit('move to point')
            elif self._state_age(now) > self.move_timeout_sec:
                self._capture_current_horizontal_hold()
                self._enter_error(
                    'Forward waypoint was not reached within the timeout.'
                )
            elif self._waypoint_is_stable():
                self.hover_started_at = now
                self._transition(
                    Phase1State.HOVER_AT_POINT,
                    (
                        'Forward waypoint reached and position is stable.'
                    ),
                )

        elif self.state == Phase1State.HOVER_AT_POINT:
            if not self._is_armed():
                self._enter_error(
                    'Vehicle disarmed unexpectedly at the waypoint.'
                )
            elif not self._is_offboard():
                self._handle_offboard_exit('waypoint hover')
            elif (
                self.hover_started_at is not None
                and now - self.hover_started_at
                >= self.hover_at_point_sec
            ):
                self._transition(
                    Phase1State.LANDING,
                    'Waypoint hover completed; requesting landing.',
                )

    def _handle_offboard_exit(self, flight_phase: str) -> None:
        if self._is_auto_land():
            self._transition(
                Phase1State.LANDING,
                (
                    f'PX4 entered Auto Land during {flight_phase}; '
                    'continuing landing supervision.'
                ),
            )
            return

        if self._manual_takeover_requested():
            self._transition(
                Phase1State.MANUAL_TAKEOVER,
                (
                    f'RC pilot took over from Offboard during '
                    f'{flight_phase}.'
                ),
            )
            return

        self._enter_error(
            f'Vehicle left Offboard mode unexpectedly during {flight_phase}.'
        )

    def _run_manual_takeover(self) -> None:
        # The Bridge must not publish Offboard setpoints, request a mode,
        # issue Land, or request Disarm while the RC pilot is in control.
        if not self._is_armed():
            self._clear_flight_plan()
            self._transition(
                Phase1State.FINISHED,
                'Manual takeover completed and PX4 is disarmed.',
            )

    def _run_landing(self, now: float) -> None:
        if not self._is_armed():
            self._transition(
                Phase1State.FINISHED,
                'PX4 is disarmed; Phase 1 flight completed.',
            )
            return

        if self._state_age(now) > self.landing_timeout_sec:
            self._enter_error('Landing did not complete within the timeout.')
            return

        if self._is_offboard():
            self._publish_offboard_control_mode()
            self._publish_position_setpoint()

        auto_disarm_due = (
            self.auto_disarm_after_landing
            and not self._land_telemetry_stale(now)
            and self._is_landed()
            and self.landed_since is not None
            and now - self.landed_since >= self.auto_disarm_delay_sec
        )
        if auto_disarm_due and self._command_retry_due(now):
            self._send_vehicle_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                param1=0.0,
            )
            self.get_logger().warn('Auto-disarm command sent after landing.')
        elif (
            not self._is_auto_land()
            and self._command_retry_due(now)
        ):
            self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.get_logger().info('Land command sent.')

    def _run_finished(self, now: float) -> None:
        vehicle_safe = bool(
            not self._telemetry_stale(now)
            and self._telemetry_ready()
            and not self._land_telemetry_stale(now)
            and self.vehicle_status is not None
            and not self.vehicle_status.failsafe
            and not self._is_armed()
            and self._is_landed()
            and self._is_at_rest()
        )

        if not self.finished_ready_stability.update(vehicle_safe):
            return

        self._clear_flight_plan()

        if self._is_offboard():
            self._transition(
                Phase1State.RESETTING_HOLD,
                (
                    'Finished vehicle is safely disarmed and landed; '
                    'switching PX4 from Offboard to Hold before READY.'
                ),
            )
            return

        self._transition(
            Phase1State.READY,
            (
                'Finished vehicle remained disarmed, landed, at rest, '
                'failsafe-free, and telemetry-valid; ready for next task.'
            ),
        )

    def _run_error_failsafe(self, now: float) -> None:
        if not self._is_armed():
            return

        # Only trust a fresh landed report before requesting disarm.
        # Never use force-disarm automatically.
        if not self._land_telemetry_stale(now) and self._is_landed():
            if self._command_retry_due(now):
                self._send_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    param1=0.0,
                )
                self.get_logger().error(
                    'ERROR failsafe: vehicle is landed; '
                    'requesting normal PX4 disarm.'
                )
            return

        if self._is_offboard():
            self._publish_offboard_control_mode()
            self._publish_position_setpoint()

        if self._command_retry_due(now):
            self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.get_logger().error(
                'ERROR failsafe: vehicle is not landed; '
                'requesting PX4 Land mode.'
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

    def _publish_position_setpoint(self) -> None:
        required = (
            self.origin_z,
            self.target_z,
            self.setpoint_x,
            self.setpoint_y,
        )
        if any(value is None for value in required):
            return

        z_setpoint = self.origin_z
        if self.state in {
            Phase1State.TAKEOFF,
            Phase1State.HOVER,
            Phase1State.MOVE_TO_POINT,
            Phase1State.HOVER_AT_POINT,
            Phase1State.LANDING,
            Phase1State.ERROR,
        }:
            z_setpoint = self.target_z

        nan = float('nan')
        msg = TrajectorySetpoint()
        msg.timestamp = self._now_us()
        msg.position = [
            float(self.setpoint_x),
            float(self.setpoint_y),
            float(z_setpoint),
        ]
        msg.velocity = [nan, nan, nan]
        msg.acceleration = [nan, nan, nan]
        msg.jerk = [nan, nan, nan]
        msg.yaw = float(self.target_yaw)
        msg.yawspeed = nan
        self.trajectory_pub.publish(msg)

    def _send_vehicle_command(
        self,
        command: int,
        param1: float = 0.0,
        param2: float = 0.0,
        param3: float = 0.0,
        param4: float = 0.0,
        param5: float = 0.0,
        param6: float = 0.0,
        param7: float = 0.0,
    ) -> None:
        msg = VehicleCommand()
        msg.timestamp = self._now_us()
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.param3 = float(param3)
        msg.param4 = float(param4)
        msg.param5 = float(param5)
        msg.param6 = float(param6)
        msg.param7 = float(param7)
        msg.command = int(command)
        msg.target_system = self.target_system
        msg.target_component = self.target_component
        msg.source_system = self.source_system
        msg.source_component = self.source_component
        msg.from_external = True
        self.vehicle_command_pub.publish(msg)
        self.last_command_sent_at = time.monotonic()

    def _capture_current_horizontal_hold(self) -> None:
        if self.local_position is None:
            return

        x = float(self.local_position.x)
        y = float(self.local_position.y)
        if math.isfinite(x) and math.isfinite(y):
            self.setpoint_x = x
            self.setpoint_y = y

    def _waypoint_is_stable(self) -> bool:
        if (
            self.local_position is None
            or self.target_x is None
            or self.target_y is None
            or self.target_z is None
        ):
            return self.waypoint_stability.update(False)

        sample = WaypointSample(
            x=float(self.local_position.x),
            y=float(self.local_position.y),
            z=float(self.local_position.z),
            vx=float(self.local_position.vx),
            vy=float(self.local_position.vy),
            vz=float(self.local_position.vz),
        )
        target = WaypointTarget(
            x=float(self.target_x),
            y=float(self.target_y),
            z=float(self.target_z),
            yaw=float(self.target_yaw),
        )
        arrived = waypoint_arrival_condition(
            sample=sample,
            target=target,
            horizontal_tolerance_m=self.horizontal_tolerance_m,
            vertical_tolerance_m=self.move_vertical_tolerance_m,
            horizontal_speed_tolerance_mps=(
                self.horizontal_speed_tolerance_mps
            ),
            vertical_speed_tolerance_mps=(
                self.vertical_speed_tolerance_mps
            ),
        )
        return self.waypoint_stability.update(arrived)

    def _takeoff_is_stable(self) -> bool:
        if self.local_position is None or self.target_z is None:
            return False
        altitude_ok = (
            abs(float(self.local_position.z) - self.target_z)
            <= self.altitude_tolerance_m
        )
        vertical_speed_ok = (
            math.isfinite(float(self.local_position.vz))
            and abs(float(self.local_position.vz))
            <= self.vertical_speed_tolerance_mps
        )
        return self.takeoff_stability.update(
            altitude_ok and vertical_speed_ok
        )

    def _flight_ready_error(self) -> Optional[str]:
        now = time.monotonic()

        if self._telemetry_stale(now):
            return 'PX4 telemetry is stale.'

        if self.vehicle_status is None:
            return 'PX4 vehicle status is unavailable.'

        if self.local_position is None:
            return 'PX4 local position is unavailable.'

        if self.land_detected is None:
            return 'PX4 land detector status is unavailable.'

        if self._land_telemetry_stale(now):
            return 'PX4 land detector telemetry is stale.'

        position = self.local_position
        gate_input = StartGateInput(
            failsafe=bool(self.vehicle_status.failsafe),
            landed=bool(self.land_detected.landed),
            xy_valid=bool(position.xy_valid),
            z_valid=bool(position.z_valid),
            x=float(position.x),
            y=float(position.y),
            z=float(position.z),
            heading=float(position.heading),
        )
        return evaluate_start_gate(gate_input)

    def _telemetry_ready(self) -> bool:
        if self.vehicle_status is None or self.local_position is None:
            return False
        position = self.local_position
        coordinates_valid = all(
            math.isfinite(float(value))
            for value in (position.x, position.y, position.z)
        )
        return bool(position.xy_valid and position.z_valid and coordinates_valid)

    def _land_telemetry_stale(self, now: float) -> bool:
        if self.last_land_rx_at is None:
            return True
        return (
            now - self.last_land_rx_at
            > self.land_telemetry_timeout_sec
        )

    def _telemetry_stale(self, now: float) -> bool:
        if self.last_status_rx_at is None or self.last_position_rx_at is None:
            return True
        return (
            now - self.last_status_rx_at > self.telemetry_timeout_sec
            or now - self.last_position_rx_at > self.telemetry_timeout_sec
        )

    def _manual_takeover_requested(self) -> bool:
        if self.vehicle_status is None:
            return False

        intention = int(
            self.vehicle_status.nav_state_user_intention
        )
        actual = int(self.vehicle_status.nav_state)

        return bool(
            not self.vehicle_status.failsafe
            and intention in self.PILOT_TAKEOVER_STATES
            and actual in self.PILOT_TAKEOVER_STATES
            and intention == actual
        )

    def _is_offboard(self) -> bool:
        return bool(
            self.vehicle_status is not None
            and self.vehicle_status.nav_state
            == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )

    def _is_auto_land(self) -> bool:
        return bool(
            self.vehicle_status is not None
            and self.vehicle_status.nav_state
            == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
        )

    def _is_armed(self) -> bool:
        return bool(
            self.vehicle_status is not None
            and self.vehicle_status.arming_state
            == VehicleStatus.ARMING_STATE_ARMED
        )

    def _is_landed(self) -> bool:
        return bool(self.land_detected is not None and self.land_detected.landed)

    def _is_at_rest(self) -> bool:
        return bool(
            self.land_detected is not None
            and getattr(self.land_detected, 'at_rest', False)
        )

    def _command_retry_due(self, now: float) -> bool:
        return now - self.last_command_sent_at >= self.command_retry_sec

    def _state_age(self, now: Optional[float] = None) -> float:
        if now is None:
            now = time.monotonic()
        return now - self.state_entered_at

    def _transition(self, new_state: Phase1State, reason: str) -> None:
        if self.state == new_state and self.state_reason == reason:
            return
        old_state = self.state
        self.state = new_state
        self.state_reason = reason
        self.state_entered_at = time.monotonic()
        self.last_command_sent_at = 0.0
        if new_state != Phase1State.TAKEOFF:
            self.takeoff_stability.reset()
        self.get_logger().info(
            f'State: {old_state.value} -> {new_state.value}: {reason}'
        )
        self._publish_state()
        self._publish_status()

    def _enter_error(self, reason: str) -> None:
        self.get_logger().error(reason)
        self._transition(Phase1State.ERROR, reason)

    def _publish_state(self) -> None:
        msg = String()
        msg.data = self.state.value
        self.state_pub.publish(msg)

    def _publish_status(self) -> None:
        position = None
        if self.local_position is not None:
            position = {
                'x': float(self.local_position.x),
                'y': float(self.local_position.y),
                'z': float(self.local_position.z),
                'vz': float(self.local_position.vz),
            }

        status = {
            'state': self.state.value,
            'reason': self.state_reason,
            'armed': self._is_armed(),
            'offboard': self._is_offboard(),
            'auto_land': self._is_auto_land(),
            'landed': self._is_landed(),
            'position_ned_m': position,
            'origin_ned_m': {
                'x': self.origin_x,
                'y': self.origin_y,
                'z': self.origin_z,
            },
            'target_ned_m': {
                'x': self.target_x,
                'y': self.target_y,
                'z': self.target_z,
                'yaw': self.target_yaw,
            },
            'commanded_ned_m': {
                'x': self.setpoint_x,
                'y': self.setpoint_y,
                'z': self.target_z,
            },
            'target_z_ned_m': self.target_z,
            'takeoff_height_m': self.takeoff_height_m,
            'state_age_sec': round(self._state_age(), 3),
        }
        msg = String()
        msg.data = json.dumps(status, ensure_ascii=False, allow_nan=True)
        self.status_pub.publish(msg)


def main(args=None) -> None:
    """Start the Phase 1 bridge node."""
    rclpy.init(args=args)
    node = PX4VLAPhase1Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Phase 1 bridge stopped by user.')
    except ExternalShutdownException:
        # SIGTERM/SIGINT may already have shut down the ROS context.
        pass
    finally:
        try:
            node.destroy_node()
        finally:
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
