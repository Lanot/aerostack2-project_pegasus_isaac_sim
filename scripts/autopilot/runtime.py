# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Dispatch vehicle backends to the selected autopilot."""
from .px4.runtime import create_backends as create_px4_backends
from .ardupilot.runtime import create_backends as create_ardupilot_backends


def create_backends(args, spec):
    if getattr(args, 'autopilot', 'px4') == 'ardupilot':
        return create_ardupilot_backends(args, spec)
    return create_px4_backends(args, spec)
