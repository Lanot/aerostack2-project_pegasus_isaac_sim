# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""PX4 environment files and ArduPilot SITL defaults are distinct inputs."""
import importlib.util
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import types
from unittest.mock import MagicMock, patch

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.isaacsim_app import parse_arguments
from scripts.autopilot.ardupilot.launch import sitl_command


def test_real_example_files_are_valid_launcher_inputs(tmp_path):
    world = tmp_path / 'ardupilot-world.yaml'
    world.write_text('ardupilot: {}\ndrones: [{model_name: drone0}]\n')
    args = parse_arguments(['--config', str(world), '--autopilot=ardupilot', '--ardupilot-param-file',
        str(ROOT / 'config/ardupilot/quad.common.parm'), '--print-config'])
    assert args.ardupilot_param_file == (ROOT / 'config/ardupilot/quad.common.parm').resolve()
    assert (ROOT / 'config/px4/quad.common.env').is_file()


@pytest.mark.parametrize('mode', ['px4', 'missing', 'external', 'disabled'])
def test_parameter_file_invalid_combination_fails(tmp_path, mode):
    parameter = tmp_path / 'quad.parm'
    if mode != 'missing':
        parameter.write_text('FRAME_CLASS 1\nFRAME_TYPE 1\n')
    config = tmp_path / 'world.yaml'
    config.write_text(yaml.safe_dump({'drones': [{'model_name': 'drone0'}],
        'ardupilot': {'autolaunch': mode != 'external', 'enabled': mode != 'disabled'}}))
    with pytest.raises(SystemExit):
        parse_arguments(['--config', str(config), '--autopilot=' + ('px4' if mode == 'px4' else 'ardupilot'),
                         '--ardupilot-param-file', str(parameter), '--print-config'])


@pytest.mark.parametrize('flag', ['--ardupilot-param-file', '--ardupilot_param_file='])
def test_as2_forwards_parameter_path_without_shell_sourcing(tmp_path, flag):
    capture = tmp_path / 'calls'
    stub = tmp_path / 'tmuxinator'
    stub.write_text('#!/usr/bin/env python3\nimport json,os,sys\n'
                    'with open(os.environ["CAPTURE"],"a") as f: f.write(json.dumps(sys.argv[1:])+"\\n")\n')
    stub.chmod(0o755)
    parameter = tmp_path / 'quad $(touch unexpected).parm'
    parameter.write_text('FRAME_CLASS 1\nFRAME_TYPE 1\n')
    path = os.path.relpath(parameter, ROOT)
    world = tmp_path / 'ardupilot-world.yaml'
    world.write_text('ardupilot: {}\ndrones: [{model_name: drone0}]\n')
    options = [flag + path] if flag.endswith('=') else [flag, path]
    result = subprocess.run(['bash', str(ROOT / 'launch_as2.bash'), '--autopilot=ardupilot',
        '--no-attach', '--no-log-follow', '--config', str(world), *options],
        env=dict(os.environ, PATH=str(tmp_path) + ':' + os.environ['PATH'], CAPTURE=str(capture), TMUX=''),
        capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    settings = dict(item.split('=', 1) for item in json.loads(capture.read_text()) if '=' in item)
    assert settings['ardupilot_param_file'] == str(parameter.resolve())
    assert not (tmp_path / 'unexpected').exists()
    if not shutil.which('ruby'):
        return
    settings['base_launch'] = 'true'
    ruby = 'require "erb"; require "json"; @settings=JSON.parse(ARGV[1]); puts ERB.new(File.read(ARGV[0]), trim_mode: "-").result(binding)'
    rendered = subprocess.run(['ruby', '-e', ruby, str(ROOT / 'tmuxinator/aerostack2.yaml'), json.dumps(settings)],
                             capture_output=True, text=True, check=True).stdout
    command = next(line.strip().removeprefix('- ') for line in rendered.splitlines() if 'bash launch_isaacsim.bash' in line)
    assert 'with_px4_env' not in command
    assert 'with_ardupilot_env' not in command
    (tmp_path / 'launch_isaacsim.bash').write_text('printf "%s\\n" "$@"\n')
    result = subprocess.run(['bash', '-c', command], cwd=tmp_path, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert str(parameter.resolve()) in result.stdout.splitlines()
    assert '--ardupilot-param-file' in result.stdout.splitlines()
    assert not (tmp_path / 'unexpected').exists()


def test_direct_launcher_passes_parm_to_python(tmp_path):
    interpreter = tmp_path / 'python.sh'
    interpreter.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
    interpreter.chmod(0o755)
    parameter = tmp_path / 'quad parameters.parm'
    parameter.write_text('FRAME_CLASS 1\nFRAME_TYPE 1\n')
    result = subprocess.run(['bash', str(ROOT / 'launch_isaacsim.bash'), '--autopilot=ardupilot',
                             '--ardupilot_param_file=' + str(parameter)],
        env=dict(os.environ, ISAACSIM_PYTHON=str(interpreter), ROS_DISTRO='jazzy'), capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert '--ardupilot-param-file' in result.stdout.splitlines()
    assert str(parameter.resolve()) in result.stdout.splitlines()
    assert 'command not found' not in result.stderr


def test_sitl_command_preserves_defaults_and_adds_file(tmp_path):
    tool = types.SimpleNamespace(ardupilot_dir='/ardupilot checkout', vehicle_id=2, model='JSON',
        _get_vehicle_frame=lambda: 'gazebo-iris', _sitl_already_exists=lambda: True,
        _sitl_home=lambda: '50,30,100,0')
    parameter = tmp_path / 'quad common.parm'
    command = sitl_command(tool, parameter)
    assert command[command.index('--add-param-file') + 1] == str(parameter)
    assert '--no-rebuild' in command
    assert command[command.index('--custom-location') + 1] == '50,30,100,0'
    assert command[command.index('--model') + 1] == 'JSON'
    assert command[command.index('--sysid') + 1] == '3'
    assert shlex.split(shlex.join(command)) == command


def test_parameter_backend_starts_exactly_one_parameter_aware_tool(tmp_path):
    native = types.ModuleType('pegasus.simulator.logic.backends.ardupilot_mavlink_backend')
    tools = types.ModuleType('pegasus.simulator.logic.backends.tools.ardupilot_launch_tool')
    class NativeBackend:
        def __init__(self, config):
            self._is_running = False
            self.ardupilot_tool = None
            self.ardupilot_autolaunch = True
            self.ardupilot_dir = '/ardupilot checkout'
            self._vehicle_id = 2
            self.ardupilot_vehicle_model = 'gazebo-iris'
        def start(self):
            assert self.ardupilot_tool is not None
            self._is_running = True
    class NativeTool:
        def __init__(self, directory, vehicle_id, model):
            self.ardupilot_dir, self.vehicle_id = directory, vehicle_id
            self.model = 'JSON'
            self.environment = {'TEST': 'value'}
            self.root_fs = types.SimpleNamespace(name=str(tmp_path))
        def _get_vehicle_frame(self): return 'gazebo-iris'
        def _sitl_already_exists(self): return True
        def _sitl_home(self): return None
    native.ArduPilotMavlinkBackend = NativeBackend
    tools.ArduPilotLaunchTool = NativeTool
    spec = importlib.util.spec_from_file_location('scripts.autopilot.ardupilot._test_backend',
        ROOT / 'scripts/autopilot/ardupilot/backend.py')
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {native.__name__: native, tools.__name__: tools}):
        spec.loader.exec_module(module)
    parameter = tmp_path / 'quad $(touch unexpected).parm'
    with patch.object(module.subprocess, 'Popen') as popen:
        backend = module.ConfiguredArduPilotBackend({}, parameter)
        backend.start()
        backend.start()
    popen.assert_called_once()
    command = popen.call_args.args[0]
    assert command[:5] == ['gnome-terminal', '--wait', '--', 'bash', '-c']
    sitl = shlex.split(command[5])
    assert sitl[sitl.index('--add-param-file') + 1] == str(parameter)
    assert popen.call_args.kwargs['cwd'] == str(tmp_path)
    assert backend._is_running
    assert not (tmp_path / 'unexpected').exists()


@pytest.mark.parametrize('options', [
    ['--autopilot=px4', '--ardupilot-param-file'],
    ['--autopilot=ardupilot', '--px4-env-file'],
    ['--autopilot=ardupilot', '--ardupilot-env-file'],
])
def test_as2_rejects_mismatched_and_obsolete_flags(tmp_path, options):
    parameter = tmp_path / 'quad.parm'
    parameter.write_text('FRAME_CLASS 1\n')
    result = subprocess.run(['bash', str(ROOT / 'launch_as2.bash'), *options, str(parameter)],
                            capture_output=True, text=True)
    assert result.returncode == 2
