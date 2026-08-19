#!/usr/bin/env python3
"""Test-only PX4 simulator for the VLM step controller."""

from __future__ import annotations

import math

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


class VlmFakePx4Node(Node):
    """Emulate only the PX4 messages needed by the VLM test."""

    def __init__(
        self,
        *,
        parameter_overrides=None,
    ) -> None:
        super().__init__(
            'vlm_fake_px4',
            parameter_overrides=parameter_overrides,
        )

        self.declare_parameter(
            'px4_topic_prefix',
            '/fake_fmu',
        )
        self.declare_parameter(
            'publish_rate_hz',
            20.0,
        )

        self.px4_topic_prefix = str(
            self.get_parameter(
                'px4_topic_prefix'
            ).value
        ).rstrip('/')
        self.publish_rate_hz = float(
            self.get_parameter(
                'publish_rate_hz'
            ).value
        )

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.status_pub = self.create_publisher(
            VehicleStatus,
            self._versioned_px4_topic(
                'out/vehicle_status',
                VehicleStatus,
            ),
            px4_qos,
        )
        self.position_pub = self.create_publisher(
            VehicleLocalPosition,
            self._versioned_px4_topic(
                'out/vehicle_local_position',
                VehicleLocalPosition,
            ),
            px4_qos,
        )
        self.command_ack_pub = self.create_publisher(
            VehicleCommandAck,
            self._versioned_px4_topic(
                'out/vehicle_command_ack',
                VehicleCommandAck,
            ),
            px4_qos,
        )

        self.create_subscription(
            VehicleCommand,
            self._px4_topic('in/vehicle_command'),
            self._vehicle_command_callback,
            px4_qos,
        )
        self.create_subscription(
            OffboardControlMode,
            self._px4_topic('in/offboard_control_mode'),
            self._offboard_mode_callback,
            px4_qos,
        )
        self.create_subscription(
            TrajectorySetpoint,
            self._px4_topic('in/trajectory_setpoint'),
            self._trajectory_callback,
            px4_qos,
        )

        self.nav_state = (
            VehicleStatus.NAVIGATION_STATE_AUTO_MISSION
        )
        self.arming_state = (
            VehicleStatus.ARMING_STATE_ARMED
        )

        self.x = 0.0
        self.y = 0.0
        self.z = -3.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.heading = 0.0

        self.latest_setpoint = None
        self.last_offboard_heartbeat_us = 0

        self.create_timer(
            1.0 / self.publish_rate_hz,
            self._publish_fake_telemetry,
        )

        self.get_logger().warning(
            'TEST-ONLY fake PX4 started on '
            f'{self.px4_topic_prefix}.'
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

    def _offboard_mode_callback(
        self,
        msg: OffboardControlMode,
    ) -> None:
        self.last_offboard_heartbeat_us = msg.timestamp

    def _trajectory_callback(
        self,
        msg: TrajectorySetpoint,
    ) -> None:
        self.latest_setpoint = msg

    def _vehicle_command_callback(
        self,
        msg: VehicleCommand,
    ) -> None:
        if (
            msg.command
            != VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        ):
            return

        accepted = False

        if int(round(msg.param2)) == 6:
            self.nav_state = (
                VehicleStatus.NAVIGATION_STATE_OFFBOARD
            )
            accepted = True
            self.get_logger().info(
                'Fake PX4 entered Offboard mode.'
            )

        elif (
            int(round(msg.param2)) == 4
            and int(round(msg.param3)) == 4
        ):
            self.nav_state = (
                VehicleStatus.NAVIGATION_STATE_AUTO_MISSION
            )
            accepted = True
            self.get_logger().info(
                'Fake PX4 resumed Mission mode.'
            )

        if accepted:
            ack = VehicleCommandAck()
            ack.timestamp = self._now_us()
            ack.command = msg.command
            ack.result = (
                VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED
            )
            self.command_ack_pub.publish(ack)

    def _apply_latest_setpoint(self) -> None:
        if (
            self.nav_state
            != VehicleStatus.NAVIGATION_STATE_OFFBOARD
            or self.latest_setpoint is None
        ):
            self.vx = 0.0
            self.vy = 0.0
            self.vz = 0.0
            return

        position = self.latest_setpoint.position
        velocity = self.latest_setpoint.velocity

        if all(math.isfinite(float(value)) for value in position):
            self.x = float(position[0])
            self.y = float(position[1])
            self.z = float(position[2])

        if all(math.isfinite(float(value)) for value in velocity):
            self.vx = float(velocity[0])
            self.vy = float(velocity[1])
            self.vz = float(velocity[2])
        else:
            self.vx = 0.0
            self.vy = 0.0
            self.vz = 0.0

        if math.isfinite(float(self.latest_setpoint.yaw)):
            self.heading = float(
                self.latest_setpoint.yaw
            )

    def _publish_fake_telemetry(self) -> None:
        self._apply_latest_setpoint()
        timestamp = self._now_us()

        status = VehicleStatus()
        status.timestamp = timestamp
        status.arming_state = self.arming_state
        status.nav_state = self.nav_state
        self.status_pub.publish(status)

        position = VehicleLocalPosition()
        position.timestamp = timestamp
        position.timestamp_sample = timestamp

        position.xy_valid = True
        position.z_valid = True
        position.v_xy_valid = True
        position.v_z_valid = True
        position.heading_good_for_control = True

        position.x = self.x
        position.y = self.y
        position.z = self.z

        position.vx = self.vx
        position.vy = self.vy
        position.vz = self.vz
        position.heading = self.heading

        self.position_pub.publish(position)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VlmFakePx4Node()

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
