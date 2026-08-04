"""Read-only ROS adapter for legacy VLA command topics."""

import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String

from px4_vla_bridge.legacy_command import LegacyCommandState


class LegacyCommandNode(Node):
    """Receive and validate legacy commands without controlling PX4."""

    STATUS_RATE_HZ = 2.0
    DEFAULT_ACTION_TIMEOUT_SEC = 120.0

    def __init__(self) -> None:
        super().__init__('legacy_command')

        self.declare_parameter(
            'action_timeout_sec',
            self.DEFAULT_ACTION_TIMEOUT_SEC,
        )
        self.declare_parameter(
            'status_rate_hz',
            self.STATUS_RATE_HZ,
        )

        action_timeout_sec = float(
            self.get_parameter('action_timeout_sec').value
        )
        status_rate_hz = float(
            self.get_parameter('status_rate_hz').value
        )

        if not math.isfinite(status_rate_hz) or status_rate_hz <= 0.0:
            raise ValueError(
                'status_rate_hz must be finite and greater than zero.'
            )

        self.command_state = LegacyCommandState(
            action_timeout_sec=action_timeout_sec,
        )

        self.status_pub = self.create_publisher(
            String,
            '/px4_vla/legacy_command/status',
            10,
        )

        self.create_subscription(
            String,
            '/action',
            self._action_callback,
            10,
        )
        self.create_subscription(
            Bool,
            '/takeoff',
            self._takeoff_callback,
            10,
        )

        self.status_timer = self.create_timer(
            1.0 / status_rate_hz,
            self._publish_status,
        )

        self.get_logger().info(
            'Legacy command node started in validation-only mode. '
            'PX4 control is disabled.'
        )

    @staticmethod
    def _now_seconds() -> float:
        return time.monotonic()

    def _action_callback(self, msg: String) -> None:
        try:
            command = self.command_state.accept_action(
                msg.data,
                now_sec=self._now_seconds(),
            )
        except (TypeError, ValueError) as exc:
            self.get_logger().warning(
                f'Rejected invalid legacy action: {exc}'
            )
            return

        self.get_logger().info(
            'Accepted legacy action intent: '
            f'north={command.north_intent}, '
            f'east={command.east_intent}, '
            f'vertical={command.vertical_intent}, '
            f'heading_delta_deg={command.heading_delta_deg}. '
            'No PX4 command was issued.'
        )

    def _takeoff_callback(self, msg: Bool) -> None:
        try:
            requested = self.command_state.accept_takeoff(
                msg.data,
                now_sec=self._now_seconds(),
            )
        except (TypeError, ValueError) as exc:
            self.get_logger().warning(
                f'Rejected invalid legacy takeoff value: {exc}'
            )
            return

        if requested:
            self.get_logger().warning(
                'Legacy takeoff request recorded, but automatic flight '
                'activation is disabled.'
            )
        else:
            self.get_logger().info(
                'Legacy takeoff request cleared. '
                'No landing command was issued.'
            )

    def _build_status(self, now_sec: float) -> dict:
        action = self.command_state.last_action
        action_age_sec = self.command_state.action_age_sec(now_sec)
        action_fresh = self.command_state.action_is_fresh(now_sec)

        action_payload = None
        if action is not None:
            action_payload = {
                'north_intent': action.north_intent,
                'east_intent': action.east_intent,
                'vertical_intent': action.vertical_intent,
                'heading_delta_deg': action.heading_delta_deg,
                'received_at_sec': action.received_at_sec,
            }

        if action is None:
            action_state = 'MISSING'
        elif action_fresh:
            action_state = 'FRESH'
        else:
            action_state = 'STALE'

        return {
            'mode': 'VALIDATION_ONLY',
            'px4_control_enabled': False,
            'action_state': action_state,
            'action_fresh': action_fresh,
            'action_age_sec': action_age_sec,
            'action_timeout_sec': (
                self.command_state.action_timeout_sec
            ),
            'last_action': action_payload,
            'takeoff_requested': (
                self.command_state.takeoff_requested
            ),
            'last_takeoff_update_sec': (
                self.command_state.last_takeoff_update_sec
            ),
        }

    def _publish_status(self) -> None:
        payload = self._build_status(self._now_seconds())

        msg = String()
        msg.data = json.dumps(
            payload,
            ensure_ascii=False,
            allow_nan=False,
        )
        self.status_pub.publish(msg)


def main(args=None) -> None:
    """Start the validation-only legacy command node."""
    rclpy.init(args=args)
    node = LegacyCommandNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info(
            'Legacy command node stopped by user.'
        )
    except ExternalShutdownException:
        pass
    finally:
        try:
            node.destroy_node()
        finally:
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
