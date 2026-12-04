# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Validate PX4 world settings without importing Pegasus or Isaac Sim."""


def validate_world_config(world):
    """Populate the existing PX4 schema defaults and validate field types."""
    px4 = world.setdefault('px4', {})
    if not isinstance(px4, dict):
        raise ValueError('px4 must be a mapping')
    for key in ('enabled', 'autolaunch', 'enable_lockstep'):
        px4.setdefault(key, True)
        if not isinstance(px4[key], bool):
            raise ValueError(f'px4.{key} must be a boolean')
    px4.setdefault('model', 'gazebo-classic_iris')
    if not isinstance(px4['model'], str) or not px4['model']:
        raise ValueError('px4.model must be a nonempty string')


def validate_instance(instance, model_name, used_instances):
    """Reserve a unique PX4 instance while retaining the existing error messages."""
    if isinstance(instance, bool) or not isinstance(instance, int) or not 0 <= instance <= 254:
        raise ValueError(f'{model_name}.instance must be an integer in 0..254')
    if instance in used_instances:
        raise ValueError(f'Duplicate PX4 instance: {instance}')
    used_instances.add(instance)
    return instance
