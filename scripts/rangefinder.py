"""Single-beam rangefinder configuration and measurement model (no Kit imports).

Simulates centimeter distance measurements for MAVLink and ROS 2 consumers.
"""
import math
import re

MODEL_TYPE = 'rangefinder'
SENSOR_TYPE = 'Rangefinder'
# Body FLU directions and MAV_SENSOR_ORIENTATION values (body FRD).
ORIENTATIONS = {
    'downward': ((0, 0, -1), 25), 'upward': ((0, 0, 1), 24),
    'forward': ((1, 0, 0), 0), 'backward': ((-1, 0, 0), 12),
    'left': ((0, 1, 0), 6), 'right': ((0, -1, 0), 2),
}
DEFAULTS = {
    'frequency': 50.0, 'min_distance': 0.05, 'max_distance': 40.0,
    'position': [0.0, 0.0, -0.1], 'orientation': 'downward',
    'sensor_id': 0, 'noise_stddev': 0.0, 'field_of_view': math.radians(0.5),
}


def validate_rangefinder(payload, physics_hz):
    """Normalize settings; distance/position are meters, position is body FLU."""
    name = payload.get('model_name', 'rangefinder')
    if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name):
        raise ValueError('Rangefinder model_name must be a valid ROS/USD name')
    config = payload.get('config', {})
    if not isinstance(config, dict):
        raise ValueError(f'{name}: rangefinder config must be a mapping')
    unknown = config.keys() - DEFAULTS.keys()
    if unknown:
        raise ValueError(f'{name}: unknown rangefinder settings: {sorted(unknown)}')
    settings = {**DEFAULTS, 'frequency': min(50.0, physics_hz), **config}
    for key in ('frequency', 'min_distance', 'max_distance', 'noise_stddev', 'field_of_view'):
        value = settings[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{name}: {key} must be finite')
    if not 0 < settings['frequency'] <= physics_hz:
        raise ValueError(f'{name}: frequency must be positive and <= physics_hz')
    if not 0.01 <= settings['min_distance'] < settings['max_distance'] <= 40.0:
        raise ValueError(f'{name}: require 0.01 <= min_distance < max_distance <= 40 meters')
    if math.ceil(settings['min_distance'] * 100 - 1e-9) > math.floor(settings['max_distance'] * 100 + 1e-9):
        raise ValueError(f'{name}: distance limits must include a whole centimeter measurement')
    if settings['noise_stddev'] < 0 or not 0 < settings['field_of_view'] < math.pi:
        raise ValueError(f'{name}: noise_stddev must be nonnegative and field_of_view in (0, pi) radians')
    if not isinstance(settings['orientation'], str) or settings['orientation'] not in ORIENTATIONS:
        raise ValueError(f'{name}: orientation must be one of {list(ORIENTATIONS)}')
    sensor_id = settings['sensor_id']
    if isinstance(sensor_id, bool) or not isinstance(sensor_id, int) or not 0 <= sensor_id <= 255:
        raise ValueError(f'{name}: sensor_id must be an integer in [0, 255]')
    position = settings['position']
    if not isinstance(position, (list, tuple)) or len(position) != 3 or any(
        isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in position
    ):
        raise ValueError(f'{name}: position must contain three finite numbers in meters')
    settings['position'] = list(map(float, position))
    settings['model_name'] = name
    return settings


def rangefinder_settings(payloads, physics_hz):
    settings = [validate_rangefinder(p, physics_hz) for p in payloads if p['model_type'] == MODEL_TYPE]
    for key in ('model_name', 'sensor_id'):
        if len({s[key] for s in settings}) != len(settings):
            raise ValueError(f'Rangefinder {key} must be unique per drone')
    return settings


def beam_pose(position, attitude_xyzw, settings):
    """Use live state, including when USD/Fabric transform writes are disabled."""
    import numpy as np
    from scipy.spatial.transform import Rotation

    rotation = Rotation.from_quat(attitude_xyzw)
    origin = np.asarray(position) + rotation.apply(settings['position'])
    direction = rotation.apply(ORIENTATIONS[settings['orientation']][0])
    return tuple(map(float, origin)), tuple(map(float, direction))


def ray_distance(query, origin, direction, maximum, vehicle_path):
    """Find nearest non-self collision; PhysX hit callbacks are not sorted."""
    nearest = math.inf

    def report(hit):
        nonlocal nearest
        # Isaac Sim 6.2 returns a typed RaycastHit; older APIs use dictionaries.
        read = hit.get if isinstance(hit, dict) else lambda key, default=None: getattr(hit, key, default)
        for field in ('collision', 'rigid_body', 'rigidBody'):
            path = str(read(field, ''))
            if path == vehicle_path or path.startswith(vehicle_path + '/'):
                return True
        distance = float(read('distance'))
        if math.isfinite(distance) and 0 <= distance <= maximum:
            nearest = min(nearest, distance)
        return True

    # Imported terrain can contain reversed triangle winding. Detect either side.
    query.raycast_all(origin, direction, maximum, report, True)
    return nearest


def measurement(distance, settings, time_seconds, rng):
    """Quantize to cm; invalid returns stay outside the advertised valid range."""
    minimum_cm = math.ceil(settings['min_distance'] * 100 - 1e-9)
    maximum_cm = math.floor(settings['max_distance'] * 100 + 1e-9)
    valid = math.isfinite(distance) and settings['min_distance'] <= distance <= settings['max_distance']
    if valid:
        noisy = distance + (rng.normal(0, settings['noise_stddev']) if settings['noise_stddev'] else 0)
        current_cm = max(minimum_cm, min(maximum_cm, int(round(noisy * 100))))
    elif math.isfinite(distance) and distance < settings['min_distance']:
        current_cm = minimum_cm - 1
    else:
        current_cm = maximum_cm + 1
    # MAVLink variance is cm^2; 255 means unknown.
    variance = settings['noise_stddev'] ** 2 * 10000
    covariance = int(round(variance)) if variance < 254.5 else 255
    return dict(
        time_boot_ms=int(round(time_seconds * 1000)) & 0xFFFFFFFF,
        min_distance=minimum_cm, max_distance=maximum_cm, current_distance=current_cm,
        type=0, id=settings['sensor_id'], orientation=ORIENTATIONS[settings['orientation']][1],
        covariance=covariance if valid else 255,
        horizontal_fov=settings['field_of_view'], vertical_fov=settings['field_of_view'],
        quaternion=[0.0, 0.0, 0.0, 0.0], signal_quality=100 if valid else 1,
        model_name=settings['model_name'], valid=valid,
        range_m=current_cm * 0.01 if valid else (-math.inf if current_cm < minimum_cm else math.inf),
    )


def create_sensor(settings):
    """Construct the Pegasus sensor only after SimulationApp has started."""
    import numpy as np
    from pegasus.simulator.logic.sensors import Sensor

    class Rangefinder(Sensor):
        def __init__(self):
            super().__init__(SENSOR_TYPE, settings['frequency'])
            self.settings = settings
            self._rng = np.random.default_rng()
            self.reset()

        def reset(self):
            self._time = self._elapsed = 0.0
            self._first_update = True
            self._query = None
            self._state = None

        def start(self):
            self.reset()
            from omni.physx import get_physx_scene_query_interface
            self._query = get_physx_scene_query_interface()

        def stop(self):
            self.reset()

        @property
        def state(self):
            return self._state

        def update(self, state, dt):
            self._time += dt
            self._elapsed += dt
            if not self._first_update and self._elapsed + 1e-9 < self._update_period:
                return None
            # Retain fractional periods: e.g. 30 Hz on 250 Hz physics stays 30 Hz.
            self._elapsed = 0.0 if self._first_update else max(0.0, self._elapsed - self._update_period)
            self._first_update = False
            if self._query is None:
                return None
            origin, direction = beam_pose(state.position, state.attitude, self.settings)
            distance = ray_distance(self._query, origin, direction,
                                    self.settings['max_distance'], self._vehicle.prim_path)
            self._state = measurement(distance, self.settings, self._time, self._rng)
            return self._state

    return Rangefinder()
