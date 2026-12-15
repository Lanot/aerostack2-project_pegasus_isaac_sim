#!/usr/bin/env python3
"""Bridge PX4 VehicleImu integration windows to sensor_msgs/Imu.

Sample timestamps are preserved (microseconds to ROS nanoseconds). A fixed
--time-offset may align clock epochs; receipt time is never used as sample time.
FRD axes are preserved unless --axes flu is selected. Camera/IMU extrinsics
must describe the selected axes. No gravity removal or rate resampling occurs.
"""

import argparse
import math
import sys

import rclpy
from px4_msgs.msg import VehicleImu
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu


def convert_imu(source, frame_id='imu', axes='frd', time_offset_ns=0):
    """Convert a valid integration window into an average angular rate/force.

    Raises ValueError for unusable samples rather than publishing invalid data.
    The timestamp identifies the PX4 sample (end of the integration window).
    """
    if axes not in ('frd', 'flu'):
        raise ValueError('axes must be frd or flu')
    if source.delta_angle_dt <= 0 or source.delta_velocity_dt <= 0:
        raise ValueError('integration durations must be positive')
    if source.delta_angle_clipping or source.delta_velocity_clipping:
        raise ValueError('IMU measurement clipped')
    if source.timestamp_sample <= 0:
        raise ValueError('timestamp_sample must be positive')
    stamp_ns = int(source.timestamp_sample) * 1000 + time_offset_ns
    if not 0 <= stamp_ns < (2**31) * 1_000_000_000:
        raise ValueError('sample timestamp is outside the ROS Time range')

    gyro = [float(v) * 1e6 / source.delta_angle_dt for v in source.delta_angle]
    accel = [float(v) * 1e6 / source.delta_velocity_dt for v in source.delta_velocity]
    if not all(math.isfinite(v) for v in gyro + accel):
        raise ValueError('non-finite IMU measurement')
    if axes == 'flu':
        gyro = [gyro[0], -gyro[1], -gyro[2]]
        accel = [accel[0], -accel[1], -accel[2]]

    result = Imu()
    result.header.stamp.sec, result.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    result.header.frame_id = frame_id
    result.angular_velocity.x, result.angular_velocity.y, result.angular_velocity.z = gyro
    result.linear_acceleration.x, result.linear_acceleration.y, result.linear_acceleration.z = accel
    # No orientation estimate is present in VehicleImu. Zero rate/accel
    # covariance means unknown, per sensor_msgs/Imu (not zero uncertainty).
    result.orientation.w = 1.0
    result.orientation_covariance[0] = -1.0
    return result


def parse_arguments(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--in', dest='input_topic', default='fmu/out/vehicle_imu',
                        help='Input VehicleImu topic (relative to namespace unless absolute)')
    parser.add_argument('--out', dest='output_topic', default='sensors/imu_px4',
                        help='Output Imu topic (relative to namespace unless absolute)')
    parser.add_argument('--namespace', default='', help='ROS namespace, for example drone0')
    parser.add_argument('--frame-id', default='imu', help='Output TF frame (not automatically namespaced)')
    parser.add_argument('--axes', choices=('frd', 'flu'), default='frd',
                        help='Output body axes: preserve PX4 FRD, or convert to FLU')
    parser.add_argument('--time-offset', type=float, default=0.0,
                        help='Fixed seconds added to timestamp_sample; does not estimate clock drift')
    options = parser.parse_args(remove_ros_args(args=argv)[1:])
    if not options.input_topic or not options.output_topic or not options.frame_id:
        parser.error('topic names and frame-id must not be empty')
    if not math.isfinite(options.time_offset):
        parser.error('time-offset must be finite')
    return options


class Px4ImuAdapter(Node):
    def __init__(self, options):
        super().__init__('px4_imu_adapter', namespace=options.namespace)
        self.frame_id = options.frame_id
        self.axes = options.axes
        self.time_offset_ns = round(options.time_offset * 1_000_000_000)
        self.publisher = self.create_publisher(Imu, options.output_topic, qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            VehicleImu, options.input_topic, self.on_imu, qos_profile_sensor_data)
        self.get_logger().info(
            f'{self.subscription.topic_name} -> {self.publisher.topic_name}; '
            f'axes={self.axes}, frame_id={self.frame_id}, '
            f'timestamp_sample offset={options.time_offset}s')

    def on_imu(self, message):
        try:
            converted = convert_imu(message, self.frame_id, self.axes, self.time_offset_ns)
        except ValueError as error:
            self.get_logger().warning(f'Skipping VehicleImu: {error}', throttle_duration_sec=5.0)
            return
        self.publisher.publish(converted)


def main(args=None):
    argv = sys.argv if args is None else [sys.argv[0], *args]
    options = parse_arguments(argv)
    rclpy.init(args=argv)
    node = None
    try:
        node = Px4ImuAdapter(options)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
