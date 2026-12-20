# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""YAML tuning paths, CLI precedence and launch-time application."""
import json
import os
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.world_config import load_world
from scripts.isaacsim_app import parse_arguments
from scripts.autopilot.files import apply_px4_environment


def world_file(tmp_path, autopilot, field, value):
    path = tmp_path / 'world.yaml'
    path.write_text(yaml.safe_dump({'drones': [{'model_name': 'drone0'}], autopilot: {field: value}}))
    return path


@pytest.mark.parametrize('autopilot,field,relative', [
    ('px4', 'env_file', 'config/px4/quad.common.env'),
    ('ardupilot', 'param_file', 'config/ardupilot/quad.common.parm'),
])
def test_project_relative_yaml_path_survives_effective_world(tmp_path, autopilot, field, relative):
    path = world_file(tmp_path, autopilot, field, relative)
    loaded = load_world(path, autopilot=autopilot)
    assert loaded[autopilot][field] == str(ROOT / relative)
    effective = tmp_path / 'elsewhere' / 'effective.yaml'
    effective.parent.mkdir()
    effective.write_text(yaml.safe_dump(loaded))
    assert load_world(effective, autopilot=autopilot)[autopilot][field] == str(ROOT / relative)
    args = parse_arguments(['--config', str(path), '--autopilot=' + autopilot, '--print-config'])
    assert getattr(args, autopilot + '_' + field) == ROOT / relative


@pytest.mark.parametrize('autopilot,field', [('px4', 'env_file'), ('ardupilot', 'param_file')])
@pytest.mark.parametrize('value', [None, False, 42, [], '', ' '])
def test_tuning_field_requires_nonempty_string(tmp_path, autopilot, field, value):
    with pytest.raises(ValueError, match=autopilot + '.' + field):
        load_world(world_file(tmp_path, autopilot, field, value), autopilot=autopilot)


@pytest.mark.parametrize('autopilot,field,flag', [
    ('px4', 'env_file', '--px4-env-file'),
    ('ardupilot', 'param_file', '--ardupilot-param-file'),
])
def test_cli_file_overrides_missing_yaml_file(tmp_path, autopilot, field, flag):
    path = world_file(tmp_path, autopilot, field, '/missing/yaml/file')
    override = tmp_path / ('override.env' if autopilot == 'px4' else 'override.parm')
    override.write_text('TEST_VALUE=42\n' if autopilot == 'px4' else 'FRAME_CLASS 1\n')
    args = parse_arguments(['--config', str(path), '--autopilot=' + autopilot,
                            flag, str(override), '--print-config'])
    assert getattr(args, autopilot + '_' + field) == override


def test_direct_python_px4_exports_are_applied_once(tmp_path):
    counter = tmp_path / 'count'
    environment = tmp_path / 'quad.env'
    environment.write_text(f'echo applied >> "{counter}"\nYAML_ENV_TEST="configured value"\n')
    with patch.dict(os.environ, {}, clear=False):
        os.environ.pop('PEGASUS_PX4_ENV_FILE_APPLIED', None)
        apply_px4_environment(environment)
        apply_px4_environment(environment)
        assert os.environ['YAML_ENV_TEST'] == 'configured value'
    assert counter.read_text().splitlines() == ['applied']


@pytest.mark.parametrize('autopilot,field', [('px4', 'env_file'), ('ardupilot', 'param_file')])
def test_direct_shell_launcher_uses_yaml_tuning(tmp_path, autopilot, field):
    tuning = tmp_path / ('tuning.env' if autopilot == 'px4' else 'tuning.parm')
    tuning.write_text('YAML_ENV_TEST=from_yaml\n' if autopilot == 'px4' else 'FRAME_CLASS 1\n')
    path = world_file(tmp_path, autopilot, field, str(tuning))
    interpreter = tmp_path / 'python.sh'
    interpreter.write_text('#!/bin/bash\nprintf "VALUE=%s\\n" "${YAML_ENV_TEST:-unset}"\nprintf "%s\\n" "$@"\n')
    interpreter.chmod(0o755)
    env = dict(os.environ, ISAACSIM_PYTHON=str(interpreter), ROS_DISTRO='jazzy')
    env.pop('PEGASUS_PX4_ENV_FILE_APPLIED', None)
    result = subprocess.run(['bash', str(ROOT / 'launch_isaacsim.bash'), '--config', str(path),
                             '--autopilot=' + autopilot], env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert str(tuning) in result.stdout.splitlines()
    if autopilot == 'px4':
        assert 'VALUE=from_yaml' in result.stdout
    else:
        assert '--ardupilot-param-file' in result.stdout
        assert 'VALUE=unset' in result.stdout


@pytest.mark.parametrize('autopilot,field', [('px4', 'env_file'), ('ardupilot', 'param_file')])
def test_as2_forwards_yaml_files_and_ignores_them_without_simulation(tmp_path, autopilot, field):
    tuning = tmp_path / ('tuning.env' if autopilot == 'px4' else 'tuning.parm')
    tuning.write_text('YAML_ENV_TEST=42\n' if autopilot == 'px4' else 'FRAME_CLASS 1\n')
    path = world_file(tmp_path, autopilot, field, str(tuning))
    capture = tmp_path / 'calls'
    stub = tmp_path / 'tmuxinator'
    stub.write_text('#!/usr/bin/env python3\nimport json,os,sys\n'
                    'with open(os.environ["CAPTURE"],"a") as f: f.write(json.dumps(sys.argv[1:])+"\\n")\n')
    stub.chmod(0o755)
    env = dict(os.environ, PATH=str(tmp_path) + ':' + os.environ['PATH'], TMUX='', CAPTURE=str(capture))
    command = ['bash', str(ROOT / 'launch_as2.bash'), '--config', str(path), '--autopilot=' + autopilot,
               '--no-attach', '--no-log-follow']
    result = subprocess.run(command, env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    settings = dict(item.split('=', 1) for item in json.loads(capture.read_text()) if '=' in item)
    assert settings[autopilot + '_' + field] == str(tuning)
    tuning.unlink()
    capture.write_text('')
    result = subprocess.run(command + ['-s'], env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    settings = dict(item.split('=', 1) for item in json.loads(capture.read_text()) if '=' in item)
    assert settings[autopilot + '_' + field] == ''
