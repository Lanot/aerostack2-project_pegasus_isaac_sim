# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Distinct localhost destinations for Pegasus, QGroundControl and MAVROS."""
from pathlib import Path
import sys
import types
from unittest.mock import MagicMock, patch

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.autopilot.ardupilot.launch import MAVLINK_BASE_PORT, sitl_command
from scripts.autopilot.ardupilot.runtime import create_backends


def test_sitl_intervals_are_numeric_and_keep_heartbeat():
    # SITL reads the file verbatim. ArduPilot 4.6 can parse a comment as "0 0".
    config = (ROOT / 'config/ardupilot/message-intervals-chan0.txt').read_text(encoding='ascii')
    rows = [line.split() for line in config.splitlines() if line.strip()]
    assert all(len(row) == 2 and all(field.isdecimal() for field in row) for row in rows)
    assert [interval for msg, interval in rows if msg == '0'] == ['500']


def tool(instance):
    return types.SimpleNamespace(ardupilot_dir='/ardupilot', vehicle_id=instance, model='JSON',
        _get_vehicle_frame=lambda: 'gazebo-iris', _sitl_already_exists=lambda: True,
        _sitl_home=lambda: None)


@pytest.mark.parametrize('instance', [0, 1, 2, 254])
@pytest.mark.parametrize('parameter_file', [None, '/tmp/quad.parm'])
def test_outputs_are_unique_and_qgc_port_is_not_simulator_port(instance, parameter_file):
    command = sitl_command(tool(instance), parameter_file)
    outputs = [command[i + 1] for i, arg in enumerate(command) if arg == '--out']
    assert outputs == [f'udpout:127.0.0.1:{14600 + instance * 10}',
                       'udpout:127.0.0.1:14550',
                       f'udpout:127.0.0.1:{14601 + instance * 10}']
    assert len(set(outputs)) == len(outputs)
    assert '--no-extra-ports' in command
    assert ('--add-param-file' in command) == (parameter_file is not None)


@pytest.mark.parametrize('parameter_file', [None, '/tmp/quad.parm'])
def test_runtime_receiver_matches_sender_and_uses_local_launch_adapter(parameter_file):
    native = types.ModuleType('pegasus.simulator.logic.backends.ardupilot_mavlink_backend')
    native.ArduPilotMavlinkBackendConfig = lambda settings: settings
    native.ArduPilotMavlinkBackend = MagicMock()
    local = types.ModuleType('scripts.autopilot.ardupilot.backend')
    local.ConfiguredArduPilotBackend = MagicMock()
    args = types.SimpleNamespace(no_ardupilot=False, no_ardupilot_autolaunch=False,
        ardupilot_dir='/ardupilot', ardupilot_model='gazebo-iris', ardupilot_param_file=parameter_file,
        world={'ardupilot': {'enable_lockstep': False}, 'simulation': {'physics_hz': 250}})
    with patch.dict(sys.modules, {native.__name__: native, local.__name__: local}):
        create_backends(args, {'instance': 1})
    settings, passed_file = local.ConfiguredArduPilotBackend.call_args.args
    assert settings['connection_type'] == 'udpin'
    assert settings['connection_ip'] == '127.0.0.1'
    assert settings['connection_baseport'] == MAVLINK_BASE_PORT
    assert passed_file == parameter_file
    native.ArduPilotMavlinkBackend.assert_not_called()


def test_pymavlink_localhost_delivery_and_reply_on_separate_receivers():
    mavutil = pytest.importorskip('pymavlink.mavutil')
    receivers, senders = [], []
    try:
        for _ in range(2):
            try:
                receiver = mavutil.mavlink_connection('udpin:127.0.0.1:0')
            except PermissionError:
                pytest.skip('Loopback sockets unavailable in this sandbox')
            receivers.append(receiver)
            port = receiver.port.getsockname()[1]
            sender = mavutil.mavlink_connection(f'udpout:127.0.0.1:{port}', source_system=1, source_component=1)
            senders.append(sender)
        assert receivers[0].port.getsockname()[1] != receivers[1].port.getsockname()[1]
        for sender in senders:
            sender.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0, 0)
        for receiver in receivers:
            heartbeat = receiver.recv_match(type='HEARTBEAT', blocking=True, timeout=3)
            assert heartbeat is not None
            assert heartbeat.get_srcSystem() == 1
            assert heartbeat.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
            receiver.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        for sender in senders:
            assert sender.recv_match(type='HEARTBEAT', blocking=True, timeout=3) is not None
    finally:
        for connection in senders + receivers:
            connection.close()
