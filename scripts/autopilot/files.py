# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Resolve optional world tuning files independently of the simulator."""
import argparse
import os
import subprocess
from pathlib import Path
import sys
import yaml

if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from scripts.autopilot.config import validate_world_config

PROJECT_ROOT = Path(__file__).resolve().parents[2]
FIELDS = {'px4': 'env_file', 'ardupilot': 'param_file'}


def resolve_tuning_files(world, autopilot='px4'):
    """Resolve only the active section; inactive tuning files are not inspected."""
    field = FIELDS[autopilot]
    settings = world[autopilot]
    if field not in settings:
        return
    value = settings[field]
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{autopilot}.{field} must be a nonempty path string')
    path = Path(value).expanduser()
    if not path.is_absolute():
        path = PROJECT_ROOT / path
    settings[field] = str(path.resolve())


def apply_px4_environment(filename):
    """Apply trusted Bash exports for direct Python launches, once per file."""
    if not filename:
        return
    filename = str(Path(filename).expanduser().resolve())
    if os.environ.get('PEGASUS_PX4_ENV_FILE_APPLIED') == filename:
        return
    result = subprocess.run(
        ['bash', '-c', 'set -euo pipefail; set -a; source "$1" >&2; set +a; env -0',
         'bash', filename], stdout=subprocess.PIPE, check=True,
    )
    if not result.stdout:
        raise RuntimeError('PX4 environment file exited before exports could be collected')
    environment = dict(os.fsdecode(entry).split('=', 1)
                       for entry in result.stdout.split(b'\0') if entry)
    os.environ.clear()
    os.environ.update(environment)
    os.environ['PEGASUS_PX4_ENV_FILE_APPLIED'] = filename


def configured_file(config_file, autopilot):
    with Path(config_file).expanduser().open(encoding='utf-8') as stream:
        world = yaml.safe_load(stream)
    if not isinstance(world, dict):
        raise ValueError('World config must be a mapping')
    validate_world_config(world, autopilot)
    resolve_tuning_files(world, autopilot)
    return world[autopilot].get(FIELDS[autopilot], '')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--autopilot', required=True, choices=('px4', 'ardupilot'))
    args = parser.parse_args()
    try:
        print(configured_file(args.config, args.autopilot))
    except (ValueError, OSError, yaml.YAMLError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()
