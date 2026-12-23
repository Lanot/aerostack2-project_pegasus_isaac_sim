# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Construct the Pegasus SITL command with additional ArduPilot defaults."""


# Keep the simulator receiver separate from QGC's wildcard UDP listener.
MAVLINK_BASE_PORT = 14600
QGC_PORT = 14550
# A separate receiver for MAVROS; Pegasus owns MAVLINK_BASE_PORT + instance * 10.
MAVROS_BASE_PORT = MAVLINK_BASE_PORT + 1


def sitl_message_intervals(config):
    """Emit only numeric pairs. ArduPilot 4.6 parses '# text' as '0 0', disabling HEARTBEAT."""
    rows = []
    for number, line in enumerate(config.splitlines(), 1):
        fields = line.partition('#')[0].split()
        if not fields:
            continue
        if len(fields) != 2 or not all(field.isdecimal() for field in fields):
            raise ValueError(f'Invalid MAVLink message interval on line {number}: {line}')
        message_id, interval_ms = map(int, fields)
        if message_id > 0xffffff or interval_ms > 65535 or (message_id == 0 and interval_ms == 0):
            raise ValueError(f'Invalid MAVLink message interval on line {number}: {line}')
        rows.append(f'{message_id} {interval_ms}\n')
    return ''.join(rows)


def sitl_command(tool, parameter_file=None):
    command = [
        'python3', f'{tool.ardupilot_dir}/Tools/autotest/sim_vehicle.py',
        '-v', 'ArduCopter', '-f', tool._get_vehicle_frame(), '--model', tool.model,
        '-I', str(tool.vehicle_id),
        '--sysid', str(tool.vehicle_id + 1),
        '--no-extra-ports',
        '--mavproxy-args=--streamrate=-1', # Don't override extra configuration for RATES: message-intervals-chan0.txt
        '--out', f'udpout:127.0.0.1:{MAVLINK_BASE_PORT + tool.vehicle_id * 10}',
        '--out', f'udpout:127.0.0.1:{QGC_PORT}',
        '--out', f'udpout:127.0.0.1:{MAVROS_BASE_PORT + tool.vehicle_id * 10}',
        # '--console',
        # '--map',
        # '--no-mavproxy'
    ]

    if parameter_file is not None:
        command.extend(['--add-param-file', str(parameter_file)])

    if tool._sitl_already_exists():
        command.append('--no-rebuild')

    home = tool._sitl_home()
    if home is not None:
        command.extend(['--custom-location', home])

    return command
