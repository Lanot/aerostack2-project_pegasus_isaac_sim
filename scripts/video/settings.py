# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Validate per-drone video stream settings without loading ROS or the simulator."""

import re

ROS_NAME = re.compile(r'[A-Za-z_][A-Za-z0-9_]*')
ROS_PATH = re.compile(r'[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*')


def validate_video_relays(drone):
    """Return None for discovery, [] for disabled, or validated explicit streams."""
    if 'video_relays' not in drone:
        return None
    name = drone['model_name']
    streams = drone['video_relays']
    if not isinstance(streams, list):
        raise ValueError(f'{name}.video_relays must be a list; use [] to disable relays')
    used_names = set()
    for stream in streams:
        if not isinstance(stream, dict):
            raise ValueError(f'{name}.video_relays entries must be mappings')
        unknown = set(stream) - {'name', 'topic', 'port'}
        if unknown:
            raise ValueError(f'{name}.video_relays: unknown fields {sorted(unknown, key=str)}')
        stream_name = stream.get('name')
        if not isinstance(stream_name, str) or not ROS_NAME.fullmatch(stream_name):
            raise ValueError(f'{name}.video_relays entries need a valid ROS name')
        if stream_name in used_names:
            raise ValueError(f'{name}: duplicate video relay name {stream_name!r}')
        used_names.add(stream_name)
        topic = stream.get('topic')
        if not isinstance(topic, str) or not ROS_PATH.fullmatch(topic):
            raise ValueError(
                f'{name}/{stream_name}: topic must be a relative ROS path '
                'without a leading slash; the drone namespace is added automatically')
        if 'port' in stream:
            port = stream['port']
            if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
                raise ValueError(f'{name}/{stream_name}: port must be an integer in 1..65535')
    return streams
