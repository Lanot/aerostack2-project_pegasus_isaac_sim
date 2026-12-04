# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Build per-vehicle PX4 backends after Kit and Pegasus startup."""


def create_backends(args, spec):
    """Return zero or one PX4 backend, preserving DDS routing and lockstep settings.

    Importing this module is safe during offline configuration. Even this
    function avoids Pegasus imports when PX4 is disabled.
    """
    if args.no_px4:
        return []

    from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackendConfig

    from .backend import NamespacedPX4Backend

    settings = {
        'vehicle_id': spec['instance'],
        'px4_autolaunch': not args.no_px4_autolaunch,
        'px4_dir': str(args.px4_dir),
        'px4_vehicle_model': args.px4_model,
        'enable_lockstep': args.world['px4']['enable_lockstep'],
    }
    return [NamespacedPX4Backend(
        PX4MavlinkBackendConfig(settings),
        namespace=spec.get('dds_namespace', spec['model_name']),
    )]
