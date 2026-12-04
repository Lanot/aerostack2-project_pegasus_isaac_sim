# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""PX4 CLI configuration and preflight checks, independent of Kit/ROS."""

import os
from pathlib import Path


def add_arguments(parser):
    """Register the existing PX4 directory option and its legacy spelling."""
    parser.add_argument('--px4-dir', '--px4_dir', dest='px4_dir',
                        default=os.environ.get('PX4_DIR', '~/PX4-Autopilot'))


def configure_arguments(args, world):
    """Expose validated world PX4 settings through the existing launcher fields."""
    args.no_px4 = not world['px4']['enabled']
    args.no_px4_autolaunch = not world['px4']['autolaunch']
    args.px4_model = world['px4']['model']


def validate_launch(args, parser):
    """Resolve PX4's directory and require its binary only for autolaunch."""
    args.px4_dir = Path(args.px4_dir).expanduser().resolve()
    if not args.no_px4 and not args.no_px4_autolaunch:
        binary = args.px4_dir / 'build/px4_sitl_default/bin/px4'
        if not binary.is_file():
            parser.error(f'Build PX4 SITL first: missing {binary}')
