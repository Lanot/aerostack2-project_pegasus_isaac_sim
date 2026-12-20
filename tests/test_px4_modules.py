# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Ensure offline PX4 configuration does not load simulator-only dependencies."""

from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def test_disabled_px4_and_configuration_work_without_kit_or_pegasus():
    """A fresh interpreter proves imports stay safe before simulator startup."""
    code = """import argparse
import sys
sys.path.insert(0, sys.argv[1])
sys.modules['pegasus'] = None
sys.modules['isaacsim'] = None
from scripts.autopilot.px4.cli import add_arguments, configure_arguments, validate_launch
from scripts.autopilot.px4.config import validate_world_config
from scripts.autopilot.px4.runtime import create_backends
parser = argparse.ArgumentParser()
add_arguments(parser)
args = parser.parse_args(['--px4_dir', '/nonexistent/px4'])
world = {'px4': {'enabled': False}}
validate_world_config(world)
configure_arguments(args, world)
validate_launch(args, parser)
assert create_backends(args, {}) == []
assert 'scripts.autopilot.px4.backend' not in sys.modules
"""
    subprocess.run([sys.executable, '-c', code, str(ROOT)],
                   check=True, capture_output=True, text=True)
