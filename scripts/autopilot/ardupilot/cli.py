# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""ArduPilot options and preflight checks, independent of Kit/ROS."""
import os
from pathlib import Path
from .config import validate_world_config


def configure_arguments(args, world):
    validate_world_config(world)
    settings = world['ardupilot']

    if args.ardupilot_param_file is None:
        args.ardupilot_param_file = settings.get('param_file')

    args.no_ardupilot = not settings['enabled']
    args.no_ardupilot_autolaunch = not settings['autolaunch']
    args.ardupilot_model = settings['model']

    # Never fall back to a PX4 backend when ArduPilot is selected.
    args.no_px4 = True

    if args.ardupilot_param_file is not None:
        if args.no_ardupilot or args.no_ardupilot_autolaunch:
            raise ValueError('--ardupilot-param-file requires ardupilot.enabled and ardupilot.autolaunch')

        path = Path(args.ardupilot_param_file).expanduser().resolve()
        if not path.is_file() or not os.access(path, os.R_OK):
            raise ValueError(f'ArduPilot parameter file is not a readable file: {path}')

        args.ardupilot_param_file = path


def validate_launch(args, parser):
    args.ardupilot_dir = Path(args.ardupilot_dir).expanduser().resolve()

    if not args.no_ardupilot and not args.no_ardupilot_autolaunch:
        for relative in ('Tools/autotest/sim_vehicle.py', 'build/sitl/bin/arducopter'):
            path = args.ardupilot_dir / relative

            if not path.is_file():
                parser.error(f'Build ArduPilot SITL first: missing {path}')

    if not args.no_ardupilot:
        backend = (args.pegasus_dir / 'extensions/pegasus.simulator/pegasus/simulator/'
                   'logic/backends/ardupilot_mavlink_backend.py')

        if not backend.is_file():
            parser.error(f'Pegasus ArduPilot backend not found: {backend}')
