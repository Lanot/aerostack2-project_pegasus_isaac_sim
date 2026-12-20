# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Plan discovered cameras or explicit per-drone video streams without ROS/Isaac."""
import argparse
import json
from pathlib import Path
import re
import sys

import yaml

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from scripts.video.settings import ROS_PATH, validate_video_relays
from scripts.isaacsim.camera_payloads import CAMERA_TYPES




def payloads(drone):
    """Discover cameras recursively without importing a simulator or autopilot."""
    def visit(items):
        if isinstance(items, dict):
            items = [items]
        if not isinstance(items, list):
            raise ValueError('payload must be a list or mapping')
        for item in items:
            if not isinstance(item, dict):
                raise ValueError('Each payload must be a mapping')
            yield item
            if 'payload' in item:
                yield from visit(item['payload'])
    return list(visit(drone.get('payload', [])))


def load_world(filename):
    """Read only the relay-relevant world schema; no simulator dependencies."""
    with Path(filename).expanduser().open(encoding='utf-8') as stream:
        world = yaml.safe_load(stream)
    if not isinstance(world, dict) or not isinstance(world.get('drones'), list) or not world['drones']:
        raise ValueError('World config must contain a nonempty drones list')
    for key in ('ros2', 'ros2_graphical_sensors'):
        world.setdefault(key, True)
        if not isinstance(world[key], bool):
            raise ValueError(f'{key} must be a boolean')
    names = set()
    for index, drone in enumerate(world['drones']):
        if not isinstance(drone, dict):
            raise ValueError('Each drone must be a mapping')
        name = drone.get('model_name')
        if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name):
            raise ValueError('Each drone needs a valid ROS model_name')
        if name in names:
            raise ValueError(f'Duplicate drone name: {name}')
        names.add(name)
        drone.setdefault('instance', index)
        instance = drone['instance']
        if isinstance(instance, bool) or not isinstance(instance, int) or instance < 0:
            raise ValueError(f'{name}: instance must be a nonnegative integer')
        validate_video_relays(drone)
    return world


def _automatic_port_block(drone):
    name = drone['model_name']
    match = re.fullmatch(r'drone([0-9]+)', name)
    number = int(match.group(1)) if match else drone['instance']
    base_port = 5600 + 10 * number
    if base_port + 9 > 65535:
        raise ValueError(f'{name}: UDP port block exceeds 65535')
    return base_port


def video_relays(world, host='127.0.0.1'):
    """Resolve topics and reserve explicit ports before allocating automatic ports."""
    entries, used_ports, block_owners = [], {}, {}
    for drone in world['drones']:
        name = drone['model_name']
        streams = validate_video_relays(drone)
        if streams is None:
            cameras = [p for p in payloads(drone)
                       if p['model_type'] in CAMERA_TYPES]
            if not cameras:
                continue
            if not world['ros2_graphical_sensors']:
                raise ValueError('Video relays require ros2_graphical_sensors: true')
            if not world['ros2']:
                raise ValueError('Video relays require ros2: true to publish camera images')
            if len(cameras) > 10:
                raise ValueError(f'{name}: at most 10 camera relays fit in its reserved UDP port block')
            namespace = drone.get('sensor_namespace', name)
            if not isinstance(namespace, str):
                raise ValueError(f'{name}: sensor_namespace must be a string')
            namespace = namespace.strip('/')
            if not namespace or not ROS_PATH.fullmatch(namespace):
                raise ValueError(f'{name}: sensor_namespace must be a nonempty ROS namespace')
            streams = []
            for camera in cameras:
                camera_name = camera.get('model_name', 'camera')
                kind = camera['model_type']
                color = camera.get('config', {}).get('color', kind != 'stereo_camera')
                view = 'color' if color else 'left'
                streams.append({'name': camera_name, 'topic': f'{camera_name}/{view}/image_raw'})
            validate_video_relays(dict(drone, video_relays=streams))
        else:
            # VIO and other publishers belong to the drone, independently of
            # the simulator camera's sensor_namespace or bridge settings.
            namespace = name

        if not streams:
            continue
        needs_automatic_ports = any('port' not in stream for stream in streams)
        base_port = _automatic_port_block(drone) if needs_automatic_ports else None
        if base_port is not None:
            if base_port in block_owners and block_owners[base_port] != name:
                raise ValueError(f'UDP port block collision between {block_owners[base_port]} and {name}')
            block_owners[base_port] = name
        for stream in streams:
            owner = f"{name}/{stream['name']}"
            port = stream.get('port')
            if port is not None:
                if port in used_ports:
                    raise ValueError(f'UDP port {port} collision between {used_ports[port]} and {owner}')
                used_ports[port] = owner
            entries.append((drone, namespace, stream, base_port))

    routes = []
    for drone, namespace, stream, base_port in entries:
        name = drone['model_name']
        port = stream.get('port')
        if port is None:
            port = next((p for p in range(base_port, base_port + 10) if p not in used_ports), None)
            if port is None:
                raise ValueError(f'{name}: no free automatic video ports in {base_port}..{base_port + 9}')
            used_ports[port] = f"{name}/{stream['name']}"
        routes.append(dict(drone=name, name=stream['name'], camera=stream['name'],
                           topic=f"/{namespace}/{stream['topic']}", host=host, port=port))
    return routes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--drone', required=True)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()

    try:
        world = load_world(args.config)
        if args.drone not in [d['model_name'] for d in world['drones']]:
            raise ValueError(f'Unknown drone: {args.drone}')
        routes = [route for route in video_relays(world, args.host) if route['drone'] == args.drone]
        Path(args.output).write_text(json.dumps(routes, indent=2) + '\n')
        for route in routes:
            print(f"[WARN] [video-relay] {route['drone']}/{route['name']}: "
                  f"{route['topic']} -> udp://{route['host']}:{route['port']}", file=sys.stderr, flush=True)
        if not routes:
            drone = next(d for d in world['drones'] if d['model_name'] == args.drone)
            reason = ('video_relays is empty' if 'video_relays' in drone else 'no camera payloads')
            print(f'[WARN] [video-relay] {args.drone}: {reason}; no relays started',
                  file=sys.stderr, flush=True)
    except (ValueError, OSError, yaml.YAMLError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    main()
