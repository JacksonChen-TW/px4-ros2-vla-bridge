import json
import threading
import time

import pytest
import rclpy
from px4_msgs.msg import VehicleStatus
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import Trigger

from px4_vla_bridge.vlm_fake_px4_node import VlmFakePx4Node
from px4_vla_bridge.vlm_step_controller import (
    VlmControllerState,
    VlmStepController,
)


class IntegrationProbe(Node):
    """Publish VLM commands and collect flight-controller replies."""

    def __init__(self):
        super().__init__('vlm_integration_probe')

        self.statuses = []
        self.controller_statuses = []

        self.command_pub = self.create_publisher(
            String,
            '/vlm/result',
            10,
        )
        self.start_session_client = self.create_client(
            Trigger,
            '/vlm/start_session',
        )
        self.create_subscription(
            String,
            '/vlm/step_status',
            self._status_callback,
            10,
        )
        self.create_subscription(
            String,
            '/vlm/controller_status',
            self._controller_status_callback,
            10,
        )

    def _status_callback(self, msg):
        self.statuses.append(
            json.loads(msg.data)
        )

    def _controller_status_callback(self, msg):
        self.controller_statuses.append(
            json.loads(msg.data)
        )

    def publish_command(
        self,
        command_id,
        suggested_move,
    ):
        msg = String()
        msg.data = json.dumps(
            {
                'command_id': command_id,
                'suggested_move': suggested_move,
            },
            separators=(',', ':'),
        )
        self.command_pub.publish(msg)


def wait_until(predicate, timeout_sec=5.0):
    deadline = time.monotonic() + timeout_sec

    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.01)

    raise AssertionError(
        'Timed out while waiting for integration condition.'
    )


def find_status(probe, command_id, expected_status):
    for payload in probe.statuses:
        if (
            payload.get('command_id') == command_id
            and payload.get('status') == expected_status
        ):
            return payload

    return None


def test_complete_vlm_fake_px4_sequence():
    rclpy.init(args=[])

    executor = MultiThreadedExecutor(
        num_threads=4
    )
    nodes = []
    spin_thread = None

    try:
        fake_px4 = VlmFakePx4Node(
            parameter_overrides=[
                Parameter(
                    'px4_topic_prefix',
                    value='/integration_fmu',
                ),
                Parameter(
                    'publish_rate_hz',
                    value=50.0,
                ),
            ]
        )
        controller = VlmStepController(
            parameter_overrides=[
                Parameter(
                    'execution_enabled',
                    value=True,
                ),
                Parameter(
                    'px4_topic_prefix',
                    value='/integration_fmu',
                ),
                Parameter(
                    'control_rate_hz',
                    value=50.0,
                ),
                Parameter(
                    'status_publish_rate_hz',
                    value=20.0,
                ),
                Parameter(
                    'prestream_duration_sec',
                    value=0.1,
                ),
                Parameter(
                    'command_retry_sec',
                    value=0.05,
                ),
                Parameter(
                    'telemetry_timeout_sec',
                    value=1.0,
                ),
                Parameter(
                    'mode_timeout_sec',
                    value=2.0,
                ),
                Parameter(
                    'step_timeout_sec',
                    value=4.0,
                ),
                Parameter(
                    'stable_time_sec',
                    value=0.1,
                ),
            ]
        )
        probe = IntegrationProbe()

        nodes.extend(
            [fake_px4, controller, probe]
        )

        for node in nodes:
            executor.add_node(node)

        spin_thread = threading.Thread(
            target=executor.spin,
            daemon=True,
        )
        spin_thread.start()

        wait_until(
            lambda: (
                probe.command_pub.get_subscription_count()
                >= 1
            ),
            timeout_sec=3.0,
        )
        wait_until(
            probe.start_session_client.service_is_ready,
            timeout_sec=3.0,
        )
        wait_until(
            controller._telemetry_ready,
            timeout_sec=3.0,
        )

        # Allow the Offboard heartbeat pre-stream to become ready.
        time.sleep(0.2)

        start_future = (
            probe.start_session_client.call_async(
                Trigger.Request()
            )
        )
        wait_until(
            start_future.done,
            timeout_sec=3.0,
        )

        start_response = start_future.result()
        assert start_response is not None
        assert start_response.success is True
        assert 'WAITING_VLM' in start_response.message

        wait_until(
            lambda: (
                controller.state
                == VlmControllerState.WAITING_VLM
            ),
            timeout_sec=3.0,
        )

        assert controller.active_command is None
        assert controller.step_plan is None
        assert controller.hold_setpoint is not None
        assert controller.hold_setpoint.x == pytest.approx(
            0.0,
            abs=0.01,
        )
        assert controller.hold_setpoint.y == pytest.approx(
            0.0,
            abs=0.01,
        )
        assert controller.hold_setpoint.z == pytest.approx(
            -3.0,
            abs=0.01,
        )

        wait_until(
            lambda: any(
                payload.get('ready_for_vlm') is True
                for payload in probe.controller_statuses
            ),
            timeout_sec=3.0,
        )

        ready_status = next(
            payload
            for payload in reversed(
                probe.controller_statuses
            )
            if payload.get('ready_for_vlm') is True
        )

        assert ready_status['state'] == 'WAITING_VLM'
        assert ready_status['hold_target'] == {
            'x': 0.0,
            'y': 0.0,
            'z': -3.0,
            'yaw': 0.0,
        }

        probe.publish_command(1, 'right')

        # Retransmission while the first command is still active
        # must not start a second movement.
        probe.publish_command(1, 'right')

        wait_until(
            lambda: find_status(
                probe,
                1,
                'completed',
            )
            is not None,
        )

        assert fake_px4.x == pytest.approx(
            0.0,
            abs=0.01,
        )
        assert fake_px4.y == pytest.approx(
            1.0,
            abs=0.01,
        )
        assert fake_px4.z == pytest.approx(
            -3.0,
            abs=0.01,
        )

        # The active duplicate must not produce another completion
        # or move the vehicle twice.
        assert len(probe.statuses) == 1

        status_count = len(probe.statuses)
        probe.publish_command(1, 'right')

        wait_until(
            lambda: len(probe.statuses) >= status_count + 1
        )

        assert probe.statuses[-1] == {
            'command_id': 1,
            'suggested_move': 'right',
            'status': 'completed',
        }

        assert fake_px4.x == pytest.approx(
            0.0,
            abs=0.01,
        )
        assert fake_px4.y == pytest.approx(
            1.0,
            abs=0.01,
        )

        status_count = len(probe.statuses)
        probe.publish_command(1, 'left')

        wait_until(
            lambda: len(probe.statuses) >= status_count + 1
        )

        assert probe.statuses[-1] == {
            'command_id': 1,
            'suggested_move': 'left',
            'status': 'failed',
            'reason': 'command_id_conflict',
        }

        # A conflicting retransmission must not alter position.
        time.sleep(0.2)
        assert fake_px4.x == pytest.approx(
            0.0,
            abs=0.01,
        )
        assert fake_px4.y == pytest.approx(
            1.0,
            abs=0.01,
        )

        probe.publish_command(2, 'left')
        wait_until(
            lambda: find_status(
                probe,
                2,
                'completed',
            )
            is not None,
        )

        assert fake_px4.x == pytest.approx(
            0.0,
            abs=0.01,
        )
        assert fake_px4.y == pytest.approx(
            0.0,
            abs=0.01,
        )

        probe.publish_command(3, 'forward')
        wait_until(
            lambda: find_status(
                probe,
                3,
                'completed',
            )
            is not None,
        )

        assert fake_px4.x == pytest.approx(
            1.0,
            abs=0.01,
        )
        assert fake_px4.y == pytest.approx(
            0.0,
            abs=0.01,
        )
        assert fake_px4.z == pytest.approx(
            -3.0,
            abs=0.01,
        )
        assert fake_px4.vx == pytest.approx(
            0.0,
            abs=0.01,
        )
        assert fake_px4.vy == pytest.approx(
            0.0,
            abs=0.01,
        )
        assert fake_px4.vz == pytest.approx(
            0.0,
            abs=0.01,
        )

        probe.publish_command(4, 'end')
        wait_until(
            lambda: find_status(
                probe,
                4,
                'mission_resumed',
            )
            is not None,
        )

        assert fake_px4.nav_state == (
            VehicleStatus.NAVIGATION_STATE_AUTO_MISSION
        )

        wait_until(
            lambda: any(
                payload.get('state') == 'MISSION'
                and payload.get('last_command_id') == 4
                for payload in probe.controller_statuses
            )
        )

        final_controller_status = next(
            payload
            for payload in reversed(
                probe.controller_statuses
            )
            if payload.get('state') == 'MISSION'
            and payload.get('last_command_id') == 4
        )

        assert final_controller_status[
            'execution_enabled'
        ] is True
        assert final_controller_status[
            'telemetry_ready'
        ] is True
        assert final_controller_status['armed'] is True
        assert final_controller_status['nav_state'] == (
            VehicleStatus.NAVIGATION_STATE_AUTO_MISSION
        )
        assert final_controller_status['offboard'] is False
        assert final_controller_status[
            'auto_mission'
        ] is True
        assert final_controller_status[
            'ready_for_vlm'
        ] is False
        assert final_controller_status[
            'active_command'
        ] is None
        assert final_controller_status[
            'step_target'
        ] is None
        assert final_controller_status[
            'last_failure_reason'
        ] is None

        position = final_controller_status[
            'current_position'
        ]
        assert position['x'] == pytest.approx(
            1.0,
            abs=0.01,
        )
        assert position['y'] == pytest.approx(
            0.0,
            abs=0.01,
        )
        assert position['z'] == pytest.approx(
            -3.0,
            abs=0.01,
        )

        assert [
            (
                payload['command_id'],
                payload['status'],
            )
            for payload in probe.statuses
        ] == [
            (1, 'completed'),
            (1, 'completed'),
            (1, 'failed'),
            (2, 'completed'),
            (3, 'completed'),
            (4, 'mission_resumed'),
        ]

    finally:
        for node in nodes:
            executor.remove_node(node)

        executor.shutdown(timeout_sec=5.0)

        if spin_thread is not None:
            spin_thread.join(timeout=5.0)
            assert not spin_thread.is_alive(), (
                'ROS executor spin thread did not stop.'
            )

        for node in nodes:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()
