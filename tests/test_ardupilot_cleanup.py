# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Project-scoped cleanup of detached SITL/GUI process families."""
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from autopilot.ardupilot.cleanup import PROJECT_TAG, INSTANCE_TAG, MARKER, owned_processes, cleanup


def process(parent=1, cwd='/unrelated', args=None, env=None):
    return dict(parent=parent, start='1', cwd=cwd, args=args or ['python3'], environment=env or {})


def test_tagged_detached_gui_processes_are_selected_by_instance(tmp_path):
    project = str(tmp_path)
    tag = {PROJECT_TAG: project, INSTANCE_TAG: '0'}
    entries = {
        100: process(args=['sim_vehicle.py'], env=tag),
        101: process(parent=100, args=['mavproxy.py']),
        102: process(parent=101, args=['python3', 'map']),
        103: process(args=['xterm', '-hold'], env=tag),
        104: process(args=['gnome-terminal-server'], env=tag),
        105: process(env={PROJECT_TAG: project, INSTANCE_TAG: '1'}),
        106: process(env={PROJECT_TAG: '/other/project', INSTANCE_TAG: '0'}),
    }
    assert owned_processes(entries, project, 0) == {100, 101, 102, 103}


def test_legacy_launch_finds_held_xterm_in_temporary_sitl_directory(tmp_path):
    with tempfile.TemporaryDirectory() as directory:
        entries = {
            100: process(cwd=directory, args=['python3', '/ardupilot/Tools/autotest/sim_vehicle.py',
                '--add-param-file', str(tmp_path / 'config/quad.parm'), '-I', '0']),
            101: process(cwd=directory, args=['xterm', '-hold', '-e', 'arducopter']),
            102: process(parent=100, args=['mavproxy.py']),
            103: process(parent=102, args=['map']),
            104: process(args=['xterm', '-hold']),
            105: process(args=['gnome-terminal-server']),
        }
        assert owned_processes(entries, tmp_path, 0) == {100, 101, 102, 103}
        assert owned_processes(entries, tmp_path, 1) == set()


def test_marker_finds_orphan_without_environment(tmp_path):
    directory = tmp_path / 'sitl'
    directory.mkdir()
    (directory / MARKER).write_text(json.dumps({'project': str(tmp_path), 'instance': 2}))
    entries = {100: process(cwd=str(directory), args=['xterm', '-hold']), 101: process()}
    assert owned_processes(entries, tmp_path, 2) == {100}
    assert owned_processes(entries, tmp_path, 1) == set()


def test_real_cleanup_stops_only_owned_process_family(tmp_path):
    project = tmp_path / 'project'
    project.mkdir()
    child_pid = tmp_path / 'child.pid'
    code = ('import subprocess,sys,time,signal; '
            'signal.signal(signal.SIGINT,signal.SIG_IGN); '
            'signal.signal(signal.SIGTERM,signal.SIG_IGN); '
            'p=subprocess.Popen([sys.executable,"-c","import time; time.sleep(60)"]); '
            'open(sys.argv[1],"w").write(str(p.pid)); time.sleep(60)')
    env = dict(os.environ, **{PROJECT_TAG: str(project), INSTANCE_TAG: '0'})
    owned = subprocess.Popen([sys.executable, '-c', code, str(child_pid)], env=env,
                              start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    unrelated = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'],
                                  start_new_session=True)
    try:
        deadline = time.monotonic() + 5
        while not child_pid.exists() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert child_pid.exists()
        count, remaining = cleanup(project=project, instance=0, grace=0.1)
        assert count >= 2
        assert remaining == []
        owned.wait(timeout=3)
        assert unrelated.poll() is None
        # Repeated stop is harmless and never picks up the unrelated process.
        assert cleanup(project=project, instance=0, grace=0.1) == (0, [])
    finally:
        for item in [owned, unrelated]:
            if item.poll() is None:
                os.killpg(item.pid, signal.SIGKILL)
            item.wait(timeout=3)


def test_stop_alias_works_outside_project_and_forwards_arguments(tmp_path):
    for name in ['stop.bash', 'stop.sh']:
        shutil.copyfile(ROOT / name, tmp_path / name)
    directory = tmp_path / 'scripts/autopilot/ardupilot'
    directory.mkdir(parents=True)
    output = tmp_path / 'steps'
    (directory / 'cleanup.py').write_text(f'with open({str(output)!r},"a") as f: f.write("cleanup\\n")\n')
    for name in ['stop_tmuxinator.bash', 'stop_tmuxinator_as2.bash',
                 'stop_tmuxinator_ground_station.bash', 'stop_tmuxinator_sitl.bash']:
        (tmp_path / name).write_text(f'echo "{name} $*" >> "{output}"\n')
    result = subprocess.run(['bash', str(tmp_path / 'stop.sh'), 'drone0,drone1'], cwd='/tmp',
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    steps = output.read_text().splitlines()
    assert steps[0] == 'cleanup'
    assert len(steps) == 5
    assert all('drone0,drone1' in step for step in steps[1:])
