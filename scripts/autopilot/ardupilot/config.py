# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Validate the ArduPilot world section without simulator imports."""


def validate_world_config(world):
    settings = world.setdefault('ardupilot', {})

    if not isinstance(settings, dict):
        raise ValueError('ardupilot must be a mapping')

    for key, default in (('enabled', True), ('autolaunch', True), ('enable_lockstep', False)):
        settings.setdefault(key, default)

        if not isinstance(settings[key], bool):
            raise ValueError(f'ardupilot.{key} must be a boolean')

    settings.setdefault('model', 'gazebo-iris')

    if not isinstance(settings['model'], str) or not settings['model']:
        raise ValueError('ardupilot.model must be a nonempty string')
