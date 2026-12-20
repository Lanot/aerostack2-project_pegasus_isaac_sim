# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Autopilot selection, environment defaults and launch forwarding without Kit."""
import json
import os
from pathlib import Path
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
from scripts.autopilot.runtime import create_backends


def config(tmp_path, **settings):
    path = tmp_path / 'world.yaml'
    path.write_text(yaml.safe_dump(dict(drones=[{'model_name': 'drone0'}], **settings)))
    return path


def test_default_px4_and_environment_fallbacks(tmp_path, monkeypatch):
    monkeypatch.setenv('PX4_DIR', str(tmp_path / 'PX4 checkout'))
    monkeypatch.setenv('ARDUPILOT_DIR', str(tmp_path / 'ArduPilot checkout'))
    args = parse_arguments(['--config', str(config(tmp_path)), '--print-config'])
    assert args.autopilot == 'px4'
    assert args.world['autopilot'] == 'px4'
    assert args.px4_dir == os.environ['PX4_DIR']
    assert args.ardupilot_dir == os.environ['ARDUPILOT_DIR']
    args = parse_arguments(['--config', str(config(tmp_path)), '--autopilot=ardupilot', '--print-config'])
    assert args.no_px4
    assert not args.no_ardupilot
    assert args.ardupilot_dir == os.environ['ARDUPILOT_DIR']
    assert args.ardupilot_model == 'gazebo-iris'


@pytest.mark.parametrize('autopilot,flag', [('px4', '--px4_dir'), ('px4', '--px4-dir'),
                                         ('ardupilot', '--ardupilot_dir'), ('ardupilot', '--ardupilot-dir')])
def test_explicit_directories_override_environment(tmp_path, monkeypatch, autopilot, flag):
    monkeypatch.setenv('PX4_DIR', '/wrong/px4')
    monkeypatch.setenv('ARDUPILOT_DIR', '/wrong/ardupilot')
    directory = str(tmp_path / 'custom checkout')
    args = parse_arguments(['--config', str(config(tmp_path)), '--autopilot', autopilot,
                            flag + '=' + directory, '--print-config'])
    assert getattr(args, autopilot + '_dir') == directory


def test_invalid_selection_and_ardupilot_settings_fail_offline(tmp_path):
    with pytest.raises(SystemExit):
        parse_arguments(['--autopilot=unknown', '--print-config'])
    for settings in [False, {'autolaunch': 'false'}, {'model': ''}]:
        with pytest.raises(SystemExit):
            parse_arguments(['--config', str(config(tmp_path, ardupilot=settings)),
                             '--autopilot=ardupilot', '--print-config'])


def test_selected_sitl_only_is_checked_before_kit(tmp_path):
    pegasus = tmp_path / 'Pegasus'
    extension = pegasus / 'extensions/pegasus.simulator'
    (extension / 'config').mkdir(parents=True)
    (extension / 'config/extension.toml').touch()
    backend = extension / 'pegasus/simulator/logic/backends/ardupilot_mavlink_backend.py'
    backend.parent.mkdir(parents=True)
    backend.touch()
    directory = tmp_path / 'ArduPilot checkout'
    argv = ['--config', str(config(tmp_path)), '--autopilot=ardupilot',
            '--ardupilot_dir', str(directory), '--px4_dir', '/missing/px4',
            '--pegasus-dir', str(pegasus)]
    with pytest.raises(SystemExit):
        parse_arguments(argv)
    for relative in ['Tools/autotest/sim_vehicle.py', 'build/sitl/bin/arducopter']:
        path = directory / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch()
    args = parse_arguments(argv)
    assert args.ardupilot_dir == directory.resolve()
    # External SITL does not require a local checkout, and does not check PX4.
    argv[1] = str(config(tmp_path, ardupilot={'autolaunch': False}))
    shutil.rmtree(directory)
    assert parse_arguments(argv).no_ardupilot_autolaunch


def test_dispatch_constructs_only_selected_backend(tmp_path):
    args = parse_arguments(['--config', str(config(tmp_path)), '--autopilot=ardupilot',
                            '--ardupilot_dir', '/my/ardupilot', '--print-config'])
    native = types.ModuleType('pegasus.simulator.logic.backends.ardupilot_mavlink_backend')
    native.ArduPilotMavlinkBackendConfig = MagicMock(side_effect=lambda settings: settings)
    native.ArduPilotMavlinkBackend = MagicMock()
    local = types.ModuleType('scripts.autopilot.ardupilot.backend')
    local.ConfiguredArduPilotBackend = MagicMock()
    with patch.dict(sys.modules, {native.__name__: native, local.__name__: local}), \
         patch('scripts.autopilot.runtime.create_px4_backends') as px4:
        result = create_backends(args, {'instance': 2})
    px4.assert_not_called()
    assert len(result) == 1
    settings = local.ConfiguredArduPilotBackend.call_args.args[0]
    assert settings['vehicle_id'] == 2
    assert settings['ardupilot_dir'] == '/my/ardupilot'
    assert settings['ardupilot_autolaunch'] is True
    assert settings['update_rate'] == args.world['simulation']['physics_hz']
    args.no_ardupilot = True
    with patch.dict(sys.modules, {native.__name__: None}):
        assert create_backends(args, {}) == []


@pytest.mark.parametrize('spelling', ['--autopilot=ardupilot', '--autopilot'])
def test_as2_forwards_selection_and_environment_paths(tmp_path, spelling):
    capture = tmp_path / 'calls.jsonl'
    stub = tmp_path / 'tmuxinator'
    stub.write_text('#!/usr/bin/env python3\nimport json,os,sys\n'
                    'with open(os.environ["CAPTURE"],"a") as f: f.write(json.dumps(sys.argv[1:])+"\\n")\n')
    stub.chmod(0o755)
    env = dict(os.environ, PATH=str(tmp_path) + ':' + os.environ['PATH'], CAPTURE=str(capture), TMUX='',
               PX4_DIR=str(tmp_path / 'PX4 checkout'), ARDUPILOT_DIR=str(tmp_path / 'AP checkout'))
    options = [spelling] if '=' in spelling else [spelling, 'ardupilot']
    result = subprocess.run(['bash', str(ROOT / 'launch_as2.bash'), '-s', '--no-attach',
                             '--no-log-follow', '--config', str(config(tmp_path, ardupilot={})), *options], env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    settings = dict(item.split('=', 1) for item in json.loads(capture.read_text()) if '=' in item)
    assert settings['autopilot'] == 'ardupilot'
    assert settings['ardupilot_dir'] == env['ARDUPILOT_DIR']
    assert settings['px4_dir'] == env['PX4_DIR']
    if not shutil.which('ruby'):
        return
    settings['base_launch'] = 'true'
    ruby = 'require "erb"; require "json"; @settings=JSON.parse(ARGV[1]); puts ERB.new(File.read(ARGV[0]), trim_mode: "-").result(binding)'
    rendered = subprocess.run(['ruby', '-e', ruby, str(ROOT / 'tmuxinator/aerostack2.yaml'), json.dumps(settings)],
                              capture_output=True, text=True, check=True).stdout
    command = next(line.strip().removeprefix('- ') for line in rendered.splitlines() if 'bash launch_isaacsim.bash' in line)
    (tmp_path / 'launch_isaacsim.bash').write_text('printf "%s\\n" "$@"\n')
    result = subprocess.run(['bash', '-c', command], cwd=tmp_path, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert '--autopilot=ardupilot' in result.stdout.splitlines()
    assert env['ARDUPILOT_DIR'] in result.stdout.splitlines()
    assert env['PX4_DIR'] in result.stdout.splitlines()


def test_as2_rejects_unknown_autopilot_before_launch(tmp_path):
    result = subprocess.run(['bash', str(ROOT / 'launch_as2.bash'), '--autopilot=unknown'],
                            capture_output=True, text=True)
    assert result.returncode == 2
    assert 'Invalid autopilot' in result.stderr
