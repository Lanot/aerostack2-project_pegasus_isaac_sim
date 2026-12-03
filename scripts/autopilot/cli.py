# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Select and validate an autopilot without loading simulator dependencies."""
import os
from pathlib import Path

from .config import validate_world_config
from .px4 import cli as px4
from .ardupilot import cli as ardupilot


def add_arguments(parser):
    parser.add_argument('--autopilot', choices=('px4', 'ardupilot'), default='px4')
    parser.add_argument('--ardupilot-param-file', '--ardupilot_param_file',
                        help='Additional ArduPilot SITL defaults (.parm), passed via --add-param-file')
    parser.add_argument('--px4-env-file', '--px4_env_file', help='PX4 Bash environment file')
    px4.add_arguments(parser)
    parser.add_argument('--ardupilot-dir', '--ardupilot_dir', dest='ardupilot_dir',
                        default=os.environ.get('ARDUPILOT_DIR') or '~/ardupilot')


def configure_arguments(args, world):
    if args.ardupilot_param_file is not None and args.autopilot != 'ardupilot':
        raise ValueError('--ardupilot-param-file requires --autopilot=ardupilot')
    if args.px4_env_file is not None and args.autopilot != 'px4':
        raise ValueError('--px4-env-file requires --autopilot=px4')
    validate_world_config(world, args.autopilot)
    world['autopilot'] = args.autopilot
    if args.autopilot == 'px4':
        px4.configure_arguments(args, world)
        if args.px4_env_file is None:
            args.px4_env_file = world['px4'].get('env_file')
        if args.px4_env_file is not None:
            path = Path(args.px4_env_file).expanduser().resolve()
            if not path.is_file() or not os.access(path, os.R_OK):
                raise ValueError(f'PX4 environment file is not a readable file: {path}')
            args.px4_env_file = path
    else:
        ardupilot.configure_arguments(args, world)


def validate_launch(args, parser):
    if args.autopilot == 'px4':
        px4.validate_launch(args, parser)
    else:
        ardupilot.validate_launch(args, parser)
