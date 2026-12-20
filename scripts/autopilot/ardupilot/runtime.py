# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Create the installed Pegasus ArduPilot backend after simulator startup."""

from .launch import MAVLINK_BASE_PORT
from scripts.isaacsim.rangefinder import rangefinder_settings


def create_backends(args, spec):
    if args.no_ardupilot:
        return []

    from pegasus.simulator.logic.backends.ardupilot_mavlink_backend import (
        ArduPilotMavlinkBackend, ArduPilotMavlinkBackendConfig,
    )

    settings = {
        'vehicle_id': spec['instance'],
        'connection_type': 'udpin',
        'connection_ip': '127.0.0.1',
        'connection_baseport': MAVLINK_BASE_PORT,
        'ardupilot_autolaunch': not args.no_ardupilot_autolaunch,
        'ardupilot_dir': str(args.ardupilot_dir),
        'ardupilot_vehicle_model': args.ardupilot_model,
        'enable_lockstep': args.world['ardupilot']['enable_lockstep'],
        'update_rate': args.world['simulation']['physics_hz'],
    }

    config = ArduPilotMavlinkBackendConfig(settings)
    sensors = rangefinder_settings(spec.get('_payloads', []), args.world['simulation']['physics_hz'])

    if not args.no_ardupilot_autolaunch or sensors:
        from .backend import ConfiguredArduPilotBackend
        return [ConfiguredArduPilotBackend(config, getattr(args, 'ardupilot_param_file', None))]

    return [ArduPilotMavlinkBackend(config)]
