import json

from px4_vla_bridge.bridge_mavlink_node import BridgeMavlinkNode


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def test_publish_bridge_event_with_valid_snapshot():
    node = object.__new__(BridgeMavlinkNode)

    class Snapshot:
        gps_lat_deg = 24.7761
        gps_lon_deg = 121.0415
        relative_altitude_m = 1.25
        satellites_used = 20
        battery_voltage_v = 15.9
        battery_current_a = 3.2
        roll_rad = 0.1
        pitch_rad = -0.2
        yaw_rad = 0.6
        flight_mode = 'AUTO'

    node.snapshot = Snapshot()
    node.bridge_event_pub = FakePublisher()

    node.attitude_valid = True
    node.gps_valid = True
    node.local_position_valid = True
    node.battery_valid = True
    node.vehicle_status_valid = True

    node.attitude_last_update_sec = 100.0
    node.gps_last_update_sec = 100.0
    node.local_position_last_update_sec = 100.0
    node.battery_last_update_sec = 100.0
    node.vehicle_status_last_update_sec = 100.0

    node._now_seconds = lambda: 100.1

    node._publish_bridge_event()

    assert len(node.bridge_event_pub.messages) == 1

    payload = json.loads(
        node.bridge_event_pub.messages[0].data
    )

    assert payload == {
        'event': 'flight_control',
        'params': {
            'GPS': {
                'lat': 24.7761,
                'lon': 121.0415,
                'alt': 1.25,
                'num_sats': 20,
            },
            'battery': {
                'voltage': 15.9,
                'current': 3.2,
            },
            'att': {
                'roll': 0.1,
                'pitch': -0.2,
                'yaw': 0.6,
            },
            'flight_mode': {
                'mode': 'AUTO',
            },
            'obstacleAvoidance': False,
        },
    }


def test_no_publish_when_telemetry_is_not_ready():
    node = object.__new__(BridgeMavlinkNode)

    node.bridge_event_pub = FakePublisher()

    node.attitude_valid = True
    node.gps_valid = True
    node.local_position_valid = False
    node.battery_valid = True
    node.vehicle_status_valid = True

    node.attitude_last_update_sec = 100.0
    node.gps_last_update_sec = 100.0
    node.local_position_last_update_sec = None
    node.battery_last_update_sec = 100.0
    node.vehicle_status_last_update_sec = 100.0

    node._now_seconds = lambda: 100.1

    node._publish_bridge_event()

    assert len(node.bridge_event_pub.messages) == 0


def test_offboard_maps_to_auto():
    node = object.__new__(BridgeMavlinkNode)

    class Snapshot:
        flight_mode = 'UNKNOWN'

    node.snapshot = Snapshot()
    node.vehicle_status_valid = False
    node.vehicle_status_last_update_sec = None
    node._now_seconds = lambda: 100.0

    class FakeStatus:
        nav_state = 14

    node._vehicle_status_callback(FakeStatus())

    assert node.snapshot.flight_mode == 'AUTO'
    assert node.vehicle_status_valid is True
    assert node.vehicle_status_last_update_sec == 100.0


def test_hold_maps_to_loiter():
    node = object.__new__(BridgeMavlinkNode)

    class Snapshot:
        flight_mode = 'UNKNOWN'

    node.snapshot = Snapshot()
    node.vehicle_status_valid = False
    node.vehicle_status_last_update_sec = None
    node._now_seconds = lambda: 100.0

    class FakeStatus:
        nav_state = 4

    node._vehicle_status_callback(FakeStatus())

    assert node.snapshot.flight_mode == 'LOITER'


class FakeLogger:
    def info(self, message):
        pass

    def warning(self, message):
        pass


def test_write_waypoints_command_success():
    node = object.__new__(BridgeMavlinkNode)
    node.bridge_event_pub = FakePublisher()
    node.waypoints = []
    node.get_logger = lambda: FakeLogger()

    class Msg:
        data = (
            '{"cmd":"write_waypoints",'
            '"coordinates":['
            '[121.0415,24.7761],'
            '[121.0417,24.7760]'
            ']}'
        )

    node._bridge_cmd_callback(Msg())

    assert node.waypoints == [
        (121.0415, 24.7761),
        (121.0417, 24.7760),
    ]

    assert len(node.bridge_event_pub.messages) == 1

    payload = json.loads(
        node.bridge_event_pub.messages[0].data
    )

    assert payload == {
        'event': 'status',
        'params': {
            'code': 501,
            'des': 'write_waypoints success',
        },
    }


def test_write_waypoints_command_failure():
    node = object.__new__(BridgeMavlinkNode)
    node.bridge_event_pub = FakePublisher()
    node.waypoints = [
        (121.0000, 24.0000),
    ]
    node.get_logger = lambda: FakeLogger()

    class Msg:
        data = (
            '{"cmd":"write_waypoints",'
            '"coordinates":[]}'
        )

    node._bridge_cmd_callback(Msg())

    # Invalid command must not overwrite the previous valid list.
    assert node.waypoints == [
        (121.0000, 24.0000),
    ]

    assert len(node.bridge_event_pub.messages) == 1

    payload = json.loads(
        node.bridge_event_pub.messages[0].data
    )

    assert payload == {
        'event': 'status',
        'params': {
            'code': 502,
            'des': 'write_waypoints fail',
        },
    }


def test_unsupported_command_does_not_execute():
    node = object.__new__(BridgeMavlinkNode)
    node.bridge_event_pub = FakePublisher()
    node.waypoints = []
    node.get_logger = lambda: FakeLogger()

    class Msg:
        data = '{"cmd":"take_off","altitude":30}'

    node._bridge_cmd_callback(Msg())

    assert node.waypoints == []
    assert len(node.bridge_event_pub.messages) == 0


def test_no_publish_when_any_required_telemetry_is_invalid():
    validity_fields = [
        'attitude_valid',
        'gps_valid',
        'local_position_valid',
        'battery_valid',
        'vehicle_status_valid',
    ]

    for invalid_field in validity_fields:
        node = object.__new__(BridgeMavlinkNode)

        node.bridge_event_pub = FakePublisher()

        node.attitude_valid = True
        node.gps_valid = True
        node.local_position_valid = True
        node.battery_valid = True
        node.vehicle_status_valid = True

        setattr(node, invalid_field, False)

        node.attitude_last_update_sec = 100.0
        node.gps_last_update_sec = 100.0
        node.local_position_last_update_sec = 100.0
        node.battery_last_update_sec = 100.0
        node.vehicle_status_last_update_sec = 100.0

        node._now_seconds = lambda: 100.1

        node._publish_bridge_event()

        assert len(node.bridge_event_pub.messages) == 0, (
            f'Unexpected publish when {invalid_field}=False'
        )


def test_no_publish_when_any_required_telemetry_is_stale():
    stale_fields = [
        'attitude_last_update_sec',
        'gps_last_update_sec',
        'local_position_last_update_sec',
        'battery_last_update_sec',
        'vehicle_status_last_update_sec',
    ]

    for stale_field in stale_fields:
        node = object.__new__(BridgeMavlinkNode)

        node.bridge_event_pub = FakePublisher()

        node.attitude_valid = True
        node.gps_valid = True
        node.local_position_valid = True
        node.battery_valid = True
        node.vehicle_status_valid = True

        node.attitude_last_update_sec = 100.0
        node.gps_last_update_sec = 100.0
        node.local_position_last_update_sec = 100.0
        node.battery_last_update_sec = 100.0
        node.vehicle_status_last_update_sec = 100.0

        setattr(node, stale_field, 0.0)

        node._now_seconds = lambda: 100.1

        node._publish_bridge_event()

        assert len(node.bridge_event_pub.messages) == 0, (
            f'Unexpected publish when {stale_field} is stale'
        )


def _make_command_only_node():
    node = object.__new__(BridgeMavlinkNode)
    node.bridge_event_pub = FakePublisher()
    node.waypoints = []
    node.get_logger = lambda: FakeLogger()
    return node


def test_set_flight_mode_is_validated_but_not_executed():
    node = _make_command_only_node()

    class Msg:
        data = '{"cmd":"set_flight_mode","mode":"AUTO"}'

    node._bridge_cmd_callback(Msg())

    assert node.waypoints == []
    assert len(node.bridge_event_pub.messages) == 0


def test_arm_is_validated_but_not_executed():
    node = _make_command_only_node()

    class Msg:
        data = '{"cmd":"arm"}'

    node._bridge_cmd_callback(Msg())

    assert node.waypoints == []
    assert len(node.bridge_event_pub.messages) == 0


def test_disarm_is_validated_but_not_executed():
    node = _make_command_only_node()

    class Msg:
        data = '{"cmd":"disarm"}'

    node._bridge_cmd_callback(Msg())

    assert node.waypoints == []
    assert len(node.bridge_event_pub.messages) == 0


def test_mission_abort_is_validated_but_not_executed():
    node = _make_command_only_node()

    class Msg:
        data = '{"cmd":"mission_abort"}'

    node._bridge_cmd_callback(Msg())

    assert len(node.bridge_event_pub.messages) == 0


def test_take_off_is_validated_but_not_executed():
    node = _make_command_only_node()

    class Msg:
        data = '{"cmd":"take_off","altitude":30}'

    node._bridge_cmd_callback(Msg())

    assert len(node.bridge_event_pub.messages) == 0


def test_invalid_take_off_is_rejected_without_status_event():
    node = _make_command_only_node()

    class Msg:
        data = '{"cmd":"take_off","altitude":0}'

    node._bridge_cmd_callback(Msg())

    assert len(node.bridge_event_pub.messages) == 0


def _make_model_input_node():
    node = object.__new__(BridgeMavlinkNode)
    node.latest_decision = None
    node.latest_vlm_result = None
    node.get_logger = lambda: FakeLogger()
    return node


def test_decision_result_stop_is_received():
    node = _make_model_input_node()

    class Msg:
        data = 'STOP'

    node._decision_result_callback(Msg())

    assert node.latest_decision == 'STOP'


def test_decision_result_go_is_received():
    node = _make_model_input_node()

    class Msg:
        data = 'GO'

    node._decision_result_callback(Msg())

    assert node.latest_decision == 'GO'


def test_invalid_decision_result_does_not_replace_latest_value():
    node = _make_model_input_node()
    node.latest_decision = 'STOP'

    class Msg:
        data = 'INVALID'

    node._decision_result_callback(Msg())

    assert node.latest_decision == 'STOP'


def test_vlm_result_is_received():
    node = _make_model_input_node()

    class Msg:
        data = (
            '{"dx":0.15,"dy":0.1,'
            '"dz":0.0,"dyaw":0.05}'
        )

    node._vlm_result_callback(Msg())

    assert node.latest_vlm_result == (
        0.15,
        0.1,
        0.0,
        0.05,
    )


def test_invalid_vlm_result_does_not_replace_latest_value():
    node = _make_model_input_node()
    node.latest_vlm_result = (
        1.0,
        2.0,
        3.0,
        0.1,
    )

    class Msg:
        data = '{"dx":0.15,"dy":0.1}'

    node._vlm_result_callback(Msg())

    assert node.latest_vlm_result == (
        1.0,
        2.0,
        3.0,
        0.1,
    )
