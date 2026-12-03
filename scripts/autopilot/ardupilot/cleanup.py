# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Stop project-owned ArduPilot trees, including detached GUI terminals."""
import argparse
import json
import os
from pathlib import Path
import signal
import tempfile
import time

PROJECT_ROOT = Path(__file__).resolve().parents[3]
PROJECT_TAG = 'PEGASUS_ARDUPILOT_PROJECT'
INSTANCE_TAG = 'PEGASUS_ARDUPILOT_INSTANCE'
MARKER = '.pegasus_ardupilot.json'


def snapshot():
    """Read same-user process identities; start times guard against PID reuse."""
    result = {}
    for directory in Path('/proc').iterdir():
        if not directory.name.isdigit():
            continue

        try:
            if directory.stat().st_uid != os.getuid():
                continue

            fields = (directory / 'stat').read_text().rsplit(')', 1)[1].split()
            if fields[0] == 'Z':
                continue
            environment = dict(entry.split('=', 1) for entry in
                (directory / 'environ').read_text(errors='surrogateescape').split('\0') if '=' in entry)
            result[int(directory.name)] = dict(
                parent=int(fields[1]), start=fields[19], environment=environment,
                args=(directory / 'cmdline').read_text(errors='surrogateescape').rstrip('\0').split('\0'),
                cwd=os.readlink(directory / 'cwd'),
            )
        except (OSError, ValueError, IndexError):
            continue

    return result


def belongs_to_project(args, project):
    """Recognize older launches by an explicit project-owned parameter file."""
    if not any(Path(arg).name == 'sim_vehicle.py' for arg in args):
        return False
    for index, arg in enumerate(args):
        value = args[index + 1] if arg == '--add-param-file' and index + 1 < len(args) else None
        if arg.startswith('--add-param-file='):
            value = arg.split('=', 1)[1]
        if value and Path(value).resolve().is_relative_to(project):
            return True
    return False


def owned_processes(processes, project, instance=None):
    project = str(Path(project).resolve())
    selected, directories = set(), set()
    for pid, info in processes.items():
        env = info['environment']
        tagged = env.get(PROJECT_TAG) == project and (
            instance is None or env.get(INSTANCE_TAG) == str(instance))
        marked = False

        try:
            marker = Path(info['cwd']) / MARKER
            if marker.stat().st_uid == os.getuid():
                data = json.loads(marker.read_text())
                marked = isinstance(data, dict) and data.get('project') == project and (
                    instance is None or data.get('instance') == instance)
        except (OSError, ValueError, TypeError):
            pass

        legacy = belongs_to_project(info['args'], Path(project))
        if legacy and instance is not None:
            args = info['args']
            legacy = '-I' in args and args.index('-I') + 1 < len(args) and args[args.index('-I') + 1] == str(instance)

        if tagged or marked or legacy:
            selected.add(pid)
            cwd = Path(info['cwd'])
            if marked or (legacy and cwd.parent == Path(tempfile.gettempdir()) and cwd.name.startswith('tmp')):
                directories.add(info['cwd'])

    # xterm -hold and detached children may outlive their original parent.
    selected.update(pid for pid, info in processes.items() if info['cwd'] in directories)
    while True:
        children = {pid for pid, info in processes.items() if info['parent'] in selected}
        if children <= selected:
            break
        selected.update(children)

    # Never terminate this cleanup process, its ancestors, or the shared desktop terminal server.
    protected = {os.getpid()}
    current = os.getpid()
    while current in processes and processes[current]['parent'] not in protected:
        current = processes[current]['parent']
        protected.add(current)
    protected.update(pid for pid, info in processes.items()
                     if any(Path(arg).name == 'gnome-terminal-server' for arg in info['args'][:1]))

    return selected - protected


def alive(pid, identity):
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        return fields[0] != 'Z' and fields[19] == identity
    except (OSError, IndexError):
        return False


def cleanup(project=PROJECT_ROOT, instance=None, grace=1.0):
    processes = snapshot()
    targets = {pid: processes[pid]['start'] for pid in owned_processes(processes, project, instance)}
    for sig, timeout in ((signal.SIGINT, grace), (signal.SIGTERM, grace), (signal.SIGKILL, 0.5)):
        for pid, identity in targets.items():

            if alive(pid, identity):
                try:
                    os.kill(pid, sig)
                except (ProcessLookupError, PermissionError):
                    pass

        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and any(alive(pid, identity) for pid, identity in targets.items()):
            time.sleep(0.05)

        if not any(alive(pid, identity) for pid, identity in targets.items()):
            break

    remaining = [pid for pid, identity in targets.items() if alive(pid, identity)]

    return len(targets), remaining


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--instance', type=int)
    args = parser.parse_args()
    count, remaining = cleanup(instance=args.instance)
    print(f'[AS2] ArduPilot cleanup: {count} project processes targeted; {len(remaining)} remaining')

    if remaining:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
