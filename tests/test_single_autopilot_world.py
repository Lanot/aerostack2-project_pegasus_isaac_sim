# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Worlds may store both autopilots; only the CLI selection is active."""
from pathlib import Path
import os
import subprocess
import sys

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.world_config import load_world
from scripts.isaacsim_app import parse_arguments
from scripts.autopilot.files import configured_file


def write_world(tmp_path, **settings):
    path = tmp_path / 'world.yaml'
    path.write_text(yaml.safe_dump(dict(drones=[{'model_name': 'drone0'}], **settings)))
    return path


@pytest.mark.parametrize('autopilot', ['px4', 'ardupilot'])
def test_both_sections_use_selected_tuning_only_and_round_trip(tmp_path, autopilot):
    settings = dict(px4={'env_file': 'config/px4/quad.common.env'},
                    ardupilot={'param_file': 'config/ardupilot/quad.common.parm'})
    path = write_world(tmp_path, **settings)
    world = load_world(path, autopilot=autopilot)
    other = 'ardupilot' if autopilot == 'px4' else 'px4'
    field = 'env_file' if autopilot == 'px4' else 'param_file'
    expected = str(ROOT / settings[autopilot][field])
    assert world[autopilot][field] == expected
    assert world[other] == settings[other]
    assert configured_file(path, autopilot) == expected
    effective = tmp_path / 'effective.yaml'
    effective.write_text(yaml.safe_dump(world))
    assert load_world(effective, autopilot=autopilot)[other] == settings[other]
    args = parse_arguments(['--config', str(effective), '--autopilot=' + autopilot, '--print-config'])
    assert str(getattr(args, autopilot + '_' + field)) == expected
    assert args.world['autopilot'] == autopilot


@pytest.mark.parametrize('autopilot', ['px4', 'ardupilot'])
@pytest.mark.parametrize('inactive', [False, None, {'enabled': 'invalid'},
                                     {'env_file': False, 'param_file': []},
                                     {'env_file': '/missing/env', 'param_file': '/missing/parm'}])
def test_inactive_section_is_not_validated_or_resolved(tmp_path, autopilot, inactive):
    other = 'ardupilot' if autopilot == 'px4' else 'px4'
    path = write_world(tmp_path, **{autopilot: {}, other: inactive})
    assert load_world(path, autopilot=autopilot)[other] == inactive
    assert configured_file(path, autopilot) == ''
    assert parse_arguments(['--config', str(path), '--autopilot=' + autopilot,
                            '--print-config']).world[other] == inactive


@pytest.mark.parametrize('autopilot', ['px4', 'ardupilot'])
@pytest.mark.parametrize('active', [False, None, {'enabled': 'invalid'}, {'model': ''}])
def test_active_section_is_still_validated(tmp_path, autopilot, active):
    other = 'ardupilot' if autopilot == 'px4' else 'px4'
    with pytest.raises(ValueError, match=autopilot):
        load_world(write_world(tmp_path, **{autopilot: active, other: {}}), autopilot=autopilot)


@pytest.mark.parametrize('autopilot', ['px4', 'ardupilot'])
def test_missing_active_section_uses_defaults_and_preserves_other(tmp_path, autopilot):
    other = 'ardupilot' if autopilot == 'px4' else 'px4'
    path = write_world(tmp_path, **{other: {'enabled': False}})
    world = load_world(path, autopilot=autopilot)
    assert world[autopilot]['enabled'] is True
    assert world[other] == {'enabled': False}


def test_default_is_px4_even_with_ardupilot_section(tmp_path):
    path = write_world(tmp_path, ardupilot={'enabled': False})
    assert load_world(path)['px4']['enabled'] is True
    assert parse_arguments(['--config', str(path), '--print-config']).autopilot == 'px4'


@pytest.mark.parametrize('autopilot', ['px4', 'ardupilot'])
def test_world_cli_accepts_both_sections(tmp_path, autopilot):
    path = write_world(tmp_path, px4={}, ardupilot={})
    result = subprocess.run([sys.executable, str(ROOT / 'scripts/world_config.py'),
                             '--config', str(path), '--autopilot', autopilot, '--names'],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == 'drone0'


def test_ardupilot_shell_launch_never_sources_px4_environment(tmp_path):
    unexpected = tmp_path / 'px4_was_sourced'
    environment = tmp_path / 'px4.env'
    environment.write_text(f'touch "{unexpected}"\n')
    parameter = tmp_path / 'ardupilot.parm'
    parameter.write_text('FRAME_CLASS 1\n')
    path = write_world(tmp_path, px4={'env_file': str(environment)},
                       ardupilot={'param_file': str(parameter)})
    interpreter = tmp_path / 'python.sh'
    interpreter.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
    interpreter.chmod(0o755)
    result = subprocess.run(['bash', str(ROOT / 'launch_isaacsim.bash'), '--autopilot=ardupilot',
                             '--config', str(path)],
        env=dict(os.environ, ISAACSIM_PYTHON=str(interpreter), ROS_DISTRO='jazzy'),
        capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert '--ardupilot-param-file' in result.stdout
    assert str(parameter) in result.stdout
    assert not unexpected.exists()
