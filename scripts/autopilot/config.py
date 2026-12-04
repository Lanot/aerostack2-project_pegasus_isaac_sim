# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Select one active autopilot from a world containing either or both sections."""
from .px4.config import validate_world_config as validate_px4
from .ardupilot.config import validate_world_config as validate_ardupilot


def validate_world_config(world, autopilot=None):
    """Validate and populate only the CLI-selected section; preserve the other."""
    selected = autopilot or 'px4'
    if selected not in ('px4', 'ardupilot'):
        raise ValueError('autopilot must be px4 or ardupilot')
    (validate_px4 if selected == 'px4' else validate_ardupilot)(world)
    return selected
