"""Pre-Kit checks and runtime dispatch for compound camera payloads."""
import math
import re

RIG_TYPES = {'stereo_camera': 'stereo', 'rgbd_camera': 'rgbd', 'realsense_camera': 'realsense'}
CAMERA_TYPES = ('hd_camera', 'camera', 'monocular_camera', *RIG_TYPES)


def validate_rig(sensor, physics_hz):
    """Reject malformed rigs before launching the expensive Kit application.

    Nominal optical profiles and their runtime validation live in Pegasus;
    this layer validates the world schema without importing that extension.
    """
    if sensor['model_type'] not in RIG_TYPES:
        return

    c = sensor.get('config', {})
    name = sensor.get('model_name', 'camera')
    if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name):
        raise ValueError('Camera rig model_name must be a ROS/USD identifier')

    allowed = {'model', 'position', 'orientation', 'frequency', 'resolution', 'color_resolution',
               'intrinsics', 'color_intrinsics', 'baseline', 'color_position', 'clipping_range',
               'color', 'depth', 'aligned_depth', 'pointcloud', 'ros_only', 'publish_tf',
               'frame_prefix', 'parent_frame', 'imu'}
    if set(c) - allowed:
        raise ValueError(f'{name}: unknown camera rig settings: {sorted(set(c) - allowed)}')

    model = c.get('model', 'd435' if sensor['model_type'] == 'realsense_camera' else 'generic')
    if not isinstance(model, str) or model.lower() not in ('generic', 'd435', 'd435i', 'd455'):
        raise ValueError(f'{name}: unsupported camera model {model!r}')

    for key in ('color', 'depth', 'aligned_depth', 'pointcloud', 'publish_tf'):
        if key in c and not isinstance(c[key], bool):
            raise ValueError(f'{name}.{key} must be a boolean')

    for key, size in [('position', 3), ('orientation', 3), ('color_position', 3),
                      ('clipping_range', 2), ('intrinsics', 4), ('color_intrinsics', 4)]:
        if key in c:
            v = c[key]
            if not isinstance(v, (list, tuple)) or len(v) != size or any(
                    isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in v):
                raise ValueError(f'{name}.{key} must contain {size} finite numbers')
            if 'intrinsics' in key and min(v[:2]) <= 0:
                raise ValueError(f'{name}.{key} requires positive focal lengths')

    for key in ('resolution', 'color_resolution'):
        if key in c and (not isinstance(c[key], (list, tuple)) or len(c[key]) != 2 or any(
                isinstance(x, bool) or not isinstance(x, int) or x <= 0 for x in c[key])):
            raise ValueError(f'{name}.{key} requires two positive integer pixel counts')

    near, far = c.get('clipping_range', [0.01, 100])
    if not 0 < near < far:
        raise ValueError(f'{name}: clipping_range requires 0 < near < far')

    baseline = c.get('baseline', 0.1)
    if isinstance(baseline, bool) or not isinstance(baseline, (int, float)) or not math.isfinite(baseline) or baseline <= 0:
        raise ValueError(f'{name}: baseline must be positive')

    color = c.get('color', sensor['model_type'] != 'stereo_camera')
    depth = c.get('depth', sensor['model_type'] != 'stereo_camera')
    if sensor['model_type'] == 'rgbd_camera' and not color:
        raise ValueError(f'{name}: rgbd_camera requires color')

    if c.get('aligned_depth', color and depth) and not (color and depth):
        raise ValueError(f'{name}: aligned_depth requires color and depth')

    if c.get('pointcloud', False) and not depth:
        raise ValueError(f'{name}: pointcloud requires depth')

    for key in ('frame_prefix', 'parent_frame'):
        if key in c and (not isinstance(c[key], str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_/]*', c[key])):
            raise ValueError(f'{name}.{key} must be a relative TF frame name')

    imu = c.get('imu', {})
    if not isinstance(imu, dict) or set(imu) - {'enabled', 'frequency', 'position', 'gyroscope', 'accelerometer'}:
        raise ValueError(f'{name}.imu has invalid settings')

    enabled = imu.get('enabled', model.lower() in ('d435i', 'd455'))
    if not isinstance(enabled, bool):
        raise ValueError(f'{name}.imu.enabled must be boolean')

    rate = imu.get('frequency', 250)
    if isinstance(rate, bool) or not isinstance(rate, (int, float)) or not math.isfinite(rate) or rate <= 0:
        raise ValueError(f'{name}.imu.frequency must be positive')

    if enabled and (rate > physics_hz or not math.isclose(physics_hz / rate, round(physics_hz / rate))):
        raise ValueError(f'{name}.imu.frequency must divide physics_hz ({physics_hz})')

    if 'position' in imu:
        v = imu['position']
        if not isinstance(v, (list, tuple)) or len(v) != 3 or any(
                isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in v):
            raise ValueError(f'{name}.imu.position must contain three finite numbers')

    for key in ('gyroscope', 'accelerometer'):
        if key in imu:
            if not isinstance(imu[key], dict):
                raise ValueError(f'{name}.imu.{key} must be a mapping')
            for field, value in imu[key].items():
                if field not in {'noise_density', 'random_walk', 'bias_correlation_time', 'turn_on_bias_sigma'}:
                    raise ValueError(f'{name}.imu.{key}: unknown setting {field}')
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0 or (
                        field == 'bias_correlation_time' and value == 0):
                    raise ValueError(f'{name}.imu.{key}.{field} is invalid')


def create_camera_rig(sensor, frequency, drone_name):
    from pegasus.simulator.logic.graphical_sensors.camera_rig import StereoCamera, RGBDCamera, RealSenseCamera
    classes = {'stereo_camera': StereoCamera, 'rgbd_camera': RGBDCamera, 'realsense_camera': RealSenseCamera}
    config = dict(sensor.get('config', {}))
    config['frequency'] = frequency
    config.setdefault('frame_prefix', drone_name)
    config.setdefault('parent_frame', drone_name + '_base_link')
    return classes[sensor['model_type']](sensor.get('model_name', 'camera'), config=config)
