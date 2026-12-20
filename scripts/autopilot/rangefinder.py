"""Shared DISTANCE_SENSOR transport over each vehicle's existing MAVLink link."""
from scripts.isaacsim.rangefinder import SENSOR_TYPE


class RangefinderMavlinkMixin:

    def update_sensor(self, sensor_type, data):
        if sensor_type != SENSOR_TYPE:
            return super().update_sensor(sensor_type, data)

        connection = self._connection

        # Wait for a heartbeat/UDP peer, so startup never writes to unopened TCP.
        if connection is None or not self._is_running or not connection.target_system:
            return

        from pymavlink.dialects.v20.common import MAVLink_distance_sensor_message

        fields = ('time_boot_ms', 'min_distance', 'max_distance', 'current_distance',
                  'type', 'id', 'orientation', 'covariance', 'horizontal_fov',
                  'vertical_fov', 'quaternion', 'signal_quality')

        # Explicit v2 message retains quality/FOV even when the shared connection
        # initially uses a v1 dialect. No process-global MAVLink dialect changes.
        connection.mav.send(MAVLink_distance_sensor_message(**{k: data[k] for k in fields}))
