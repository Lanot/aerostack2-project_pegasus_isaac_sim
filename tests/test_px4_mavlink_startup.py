"""Project MAVLink startup includes upstream once before per-instance overrides."""

import os
from pathlib import Path
import subprocess

import pytest


ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('instance', [0, 3, 10])
def test_path_override_sources_upstream_and_reuses_gcs_port(tmp_path, instance):
    upstream_dir = tmp_path / 'PX4 root/etc/init.d-posix'
    upstream_dir.mkdir(parents=True)
    (upstream_dir / 'px4-rc.mavlink').write_text(
        'upstream_runs=$(( ${upstream_runs:-0} + 1 ))\n'
        'udp_gcs_port_local=$((18570 + px4_instance))\n'
        'mavlink start -u "$udp_gcs_port_local"\n'
    )
    # Exercise sourcing through PATH with a custom directory containing spaces.
    custom_dir = tmp_path / 'project config'
    custom_dir.mkdir()
    (custom_dir / 'px4-rc.mavlink').write_text(
        (ROOT / 'config/px4/init.d-posix/px4-rc.mavlink').read_text()
    )
    commands = tmp_path / 'mavlink commands.txt'
    script = '''
set -eu
R="$TEST_PX4_ROOT/"
px4_instance="$TEST_PX4_INSTANCE"
mavlink() { printf '%s\n' "$*" >> "$TEST_MAVLINK_COMMANDS"; }
PATH="$TEST_CUSTOM_DIR:$PATH:${R}etc/init.d-posix"
. px4-rc.mavlink
[ "$upstream_runs" -eq 1 ]
'''
    result = subprocess.run(
        ['/bin/sh', '-c', script],
        cwd=tmp_path,
        env=dict(
            os.environ,
            TEST_PX4_ROOT=str(tmp_path / 'PX4 root'),
            TEST_PX4_INSTANCE=str(instance),
            TEST_CUSTOM_DIR=str(custom_dir),
            TEST_MAVLINK_COMMANDS=str(commands),
        ),
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode == 0, result.stderr
    assert commands.read_text().splitlines() == [
        f'start -u {18570 + instance}',
        f'stream -r 10 -s DISTANCE_SENSOR -u {18570 + instance}',
    ]
