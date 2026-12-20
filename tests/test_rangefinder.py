"""Range physics, timing, MAVLink wire payloads and autopilot launch defaults."""
import ast
import importlib.util
import math
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.isaacsim.rangefinder import (
    MODEL_TYPE, SENSOR_TYPE, beam_pose, create_sensor, measurement,
    rangefinder_settings, ray_distance, validate_rangefinder,
)
from scripts.autopilot.rangefinder import RangefinderMavlinkMixin
from scripts.autopilot.ardupilot.launch import sitl_command
from scripts.world_config import load_world, payloads


def settings(**config):
    return validate_rangefinder(dict(model_type=MODEL_TYPE, config=config), 250)


class Query:
    def __init__(self, hits):
        self.hits = hits
        self.calls = []

    def raycast_all(self, origin, direction, maximum, callback, both_sides):
        self.calls.append((origin, direction, maximum, both_sides))
        for hit in self.hits:
            assert callback(hit) is True
        return bool(self.hits)


def test_range_tracks_slant_and_mount_offset_in_live_body_frame():
    config = settings()
    origin, direction = beam_pose([0, 0, 10], [0, 0, 0, 1], config)
    assert origin == pytest.approx([0, 0, 9.9])
    assert direction == pytest.approx([0, 0, -1])
    q = Rotation.from_euler('x', 60, degrees=True).as_quat()
    origin, direction = beam_pose([0, 0, 10], q, config)
    assert direction == pytest.approx([0, math.sqrt(3) / 2, -0.5])
    assert -origin[2] / direction[2] == pytest.approx(19.9)


def test_self_hits_are_ignored_and_nearest_obstacle_occludes_terrain():
    query = Query([
        dict(distance=0.05, collision='/World/drone0/body/collision'),
        dict(distance=20, collision='/World/Terrain/mesh'),
        SimpleNamespace(distance=5, collision='/World/building'),
        dict(distance=0.01, collision='/World/shape', rigidBody='/World/drone0/body'),
        dict(distance=3, collision='/World/drone01/body'),
    ])
    assert ray_distance(query, (0, 0, 10), (0, 0, -1), 40, '/World/drone0') == 3
    assert query.calls[0][-1] is True
    assert math.isinf(ray_distance(Query([]), (0, 0, 10), (0, 0, -1), 40, '/World/drone0'))


@pytest.mark.parametrize('distance,current,quality,ros_range', [
    (12.345, 1234, 100, 12.34), (40, 4000, 100, 40.0),
    (0.05, 5, 100, 0.05), (0.01, 4, 1, -math.inf),
    (math.inf, 4001, 1, math.inf), (41, 4001, 1, math.inf),
])
def test_measurements_encode_valid_and_invalid_ranges(distance, current, quality, ros_range):
    data = measurement(distance, settings(), 1.234, np.random.default_rng(0))
    assert data['current_distance'] == current
    assert data['signal_quality'] == quality
    assert data['range_m'] == ros_range
    assert data['time_boot_ms'] == 1234
    assert data['orientation'] == 25
    assert data['type'] == 0


@pytest.mark.parametrize('config', [
    {'frequency': 251}, {'frequency': True}, {'max_distance': 100},
    {'min_distance': 0}, {'noise_stddev': -1}, {'field_of_view': float('nan')},
    {'sensor_id': 256}, {'sensor_id': True}, {'position': [0, 0]},
    {'min_distance': .011, 'max_distance': .019},
    {'orientation': [0, 90, 0]}, {'sensor_configuration': 'Example_Rotary'},
])
def test_invalid_config_fails_before_kit_startup(tmp_path, config):
    world = tmp_path / 'world.yaml'
    world.write_text(yaml.safe_dump({'drones': [{'model_name': 'drone0', 'payload': [
        {'model_type': MODEL_TYPE, 'config': config}]}]}))
    with pytest.raises(ValueError):
        load_world(world)


def test_nested_payload_validation_and_duplicate_ids(tmp_path):
    p = {'model_type': MODEL_TYPE, 'model_name': 'rangefinder'}
    drone = {'model_name': 'drone0', 'payload': [dict(model_type='gimbal_speed', payload=p)]}
    assert payloads(drone, warn_gimbals=False) == [p]
    with pytest.raises(ValueError, match='unique'):
        rangefinder_settings([p, dict(p, model_name='second')], 250)
    world = tmp_path / 'world.yaml'
    world.write_text(yaml.safe_dump({'drones': [dict(drone, payload=[p,
        dict(p, model_name='second', config={'sensor_id': 1})])]}))
    with pytest.raises(ValueError, match='distinct orientations'):
        load_world(world, autopilot='ardupilot')
    assert len(load_world(world, autopilot='px4')['drones']) == 1


def install_sensor_base(monkeypatch):
    # Exercise the actual installed Pegasus Sensor API without Kit initialization.
    path = Path('/home/tolik/sim/IsaacSim-Extensions/PegasusSimulator/extensions/pegasus.simulator/'
                'pegasus/simulator/logic/sensors/sensor.py')
    if not path.is_file():
        pytest.skip('Installed Pegasus Sensor API unavailable')
    tree = ast.parse(path.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Sensor')
    ns = {'State': object}
    exec(compile(ast.Module(body=[cls], type_ignores=[]), str(path), 'exec'), ns)
    module = ModuleType('pegasus.simulator.logic.sensors')
    module.Sensor = ns['Sensor']
    monkeypatch.setitem(sys.modules, module.__name__, module)


@pytest.mark.parametrize('frequency', [30, 50, 250])
def test_sensor_schedule_resets_and_uses_physics_not_render_ticks(monkeypatch, frequency):
    install_sensor_base(monkeypatch)
    sensor = create_sensor(settings(frequency=frequency))
    sensor.initialize(SimpleNamespace(prim_path='/World/drone0'), 0, 0, 0)
    sensor._query = Query([dict(distance=5, collision='/World/Terrain')])
    state = SimpleNamespace(position=[0, 0, 5.1], attitude=[0, 0, 0, 1])
    samples = [data for _ in range(2500) if (data := sensor.update(state, .004)) is not None]
    assert len(samples) == frequency * 10
    assert samples[-1]['current_distance'] == 500
    assert samples[0]['time_boot_ms'] == 4
    sensor.stop()
    assert sensor.state is None
    assert sensor._query is None
    assert sensor._time == 0


def test_ardupilot_launch_uses_only_the_selected_parameter_file(tmp_path):
    tool = SimpleNamespace(ardupilot_dir=str(tmp_path), root_fs=SimpleNamespace(name=str(tmp_path)),
        vehicle_id=0, model='JSON', _get_vehicle_frame=lambda: 'gazebo-iris',
        _sitl_already_exists=lambda: True, _sitl_home=lambda: None)
    command = sitl_command(tool, tmp_path / 'user.parm')
    files = [command[i + 1] for i, v in enumerate(command) if v == '--add-param-file']
    assert files == [str(tmp_path / 'user.parm')]
    assert list(tmp_path.iterdir()) == []


def test_existing_autopilot_files_match_the_sample_rangefinder_payload():
    world = load_world(ROOT / 'config/world.yaml')
    [config] = rangefinder_settings(payloads(world['drones'][0], warn_gimbals=False), 250)
    values = dict(line.split() for line in (ROOT / 'config/ardupilot/quad.common.parm').read_text().splitlines()
                  if line.strip() and not line.startswith('#'))
    assert values['RNGFND1_TYPE'] == '10'
    assert values['RNGFND1_ORIENT'] == '25'
    assert float(values['RNGFND1_MIN_CM']) == config['min_distance'] * 100
    assert float(values['RNGFND1_MAX_CM']) == config['max_distance'] * 100
    env = dict(line.split('=', 1) for line in (ROOT / 'config/px4/quad.common.env').read_text().splitlines()
               if line.strip() and not line.startswith('#'))
    for axis, sign, position in zip('XYZ', (1, -1, -1), config['position']):
        assert float(values['RNGFND1_POS_' + axis]) == sign * position
        assert float(env['PX4_PARAM_EKF2_RNG_POS_' + axis]) == sign * position
    assert env['PX4_PARAM_EKF2_RNG_CTRL'] == '1'


@pytest.mark.parametrize('dialect_version', ['v10', 'v20'])
def test_real_mavlink_wire_packet_keeps_v2_quality_on_existing_connections(dialect_version):
    import importlib
    dialect = importlib.import_module(f'pymavlink.dialects.{dialect_version}.common')
    from pymavlink.dialects.v20 import common as v2
    wire = bytearray()
    class Sink:
        def write(self, data): wire.extend(data)
    class Base:
        def update_sensor(self, kind, data): self.other = kind
    class Backend(RangefinderMavlinkMixin, Base): pass
    backend = Backend()
    backend._is_running = True
    backend._connection = SimpleNamespace(target_system=2,
        mav=dialect.MAVLink(Sink(), srcSystem=255, srcComponent=0))
    data = measurement(math.inf, settings(sensor_id=3), 2.5, np.random.default_rng(0))
    backend.update_sensor(SENSOR_TYPE, data)
    assert wire[0] == 0xFD
    msg = v2.MAVLink(None).parse_char(bytes(wire))
    assert msg.get_type() == 'DISTANCE_SENSOR'
    assert msg.current_distance == 4001
    assert msg.signal_quality == 1
    assert msg.id == 3
    assert msg.orientation == 25
    assert msg.horizontal_fov == pytest.approx(math.radians(.5))
    backend.update_sensor('IMU', {})
    assert backend.other == 'IMU'
    wire.clear()
    backend._connection.target_system = 0
    backend.update_sensor(SENSOR_TYPE, data)
    assert wire == b''


def test_external_ardupilot_uses_rangefinder_adapter(monkeypatch):
    from scripts.autopilot.ardupilot.runtime import create_backends
    native = ModuleType('pegasus.simulator.logic.backends.ardupilot_mavlink_backend')
    native.ArduPilotMavlinkBackendConfig = lambda x: x
    native.ArduPilotMavlinkBackend = MagicMock()
    local = ModuleType('scripts.autopilot.ardupilot.backend')
    local.ConfiguredArduPilotBackend = MagicMock()
    monkeypatch.setitem(sys.modules, native.__name__, native)
    monkeypatch.setitem(sys.modules, local.__name__, local)
    args = SimpleNamespace(no_ardupilot=False, no_ardupilot_autolaunch=True,
        ardupilot_dir='/unused', ardupilot_model='gazebo-iris', ardupilot_param_file=None,
        world={'ardupilot': {'enable_lockstep': False}, 'simulation': {'physics_hz': 250}})
    [backend] = create_backends(args, {'instance': 1, '_payloads': [{'model_type': MODEL_TYPE}]})
    native.ArduPilotMavlinkBackend.assert_not_called()
    config, parameter_file = local.ConfiguredArduPilotBackend.call_args.args
    assert config['ardupilot_autolaunch'] is False
    assert parameter_file is None
