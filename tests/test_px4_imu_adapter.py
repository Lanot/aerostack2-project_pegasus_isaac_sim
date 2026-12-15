"""Numerical, timestamp, frame and CLI checks; requires sourced ROS and px4_msgs."""

import importlib.util
from pathlib import Path
import unittest

from px4_msgs.msg import VehicleImu


NODE_PATH = Path(__file__).resolve().parents[1] / 'nodes' / 'px4_imu_adapter.py'
spec = importlib.util.spec_from_file_location('px4_imu_adapter', NODE_PATH)
adapter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(adapter)


class TestPx4ImuAdapter(unittest.TestCase):
    def sample(self):
        msg = VehicleImu()
        msg.timestamp = 40_000_000  # Publication time must not replace sample time.
        msg.timestamp_sample = 39_644_123
        msg.delta_angle = [0.004, -0.008, 0.012]
        msg.delta_velocity = [0.008, -0.016, -0.07848]
        msg.delta_angle_dt = 4000
        msg.delta_velocity_dt = 8000  # Check each duration is used independently.
        return msg

    def test_integrals_to_rates_and_gravity_preserved(self):
        result = adapter.convert_imu(self.sample())
        for actual, expected in zip(
                [result.angular_velocity.x, result.angular_velocity.y, result.angular_velocity.z,
                 result.linear_acceleration.x, result.linear_acceleration.y, result.linear_acceleration.z],
                [1., -2., 3., 1., -2., -9.81]):
            self.assertAlmostEqual(actual, expected, places=5)
        self.assertEqual(result.orientation_covariance[0], -1.)
        self.assertEqual(list(result.linear_acceleration_covariance), [0.] * 9)

    def test_sample_timestamp_conversion_and_offset(self):
        result = adapter.convert_imu(self.sample(), time_offset_ns=1_000_000_001)
        self.assertEqual(result.header.stamp.sec, 40)
        self.assertEqual(result.header.stamp.nanosec, 644_123_001)

    def test_flu_rotation_and_frame_label(self):
        result = adapter.convert_imu(self.sample(), frame_id='drone0/imu_flu', axes='flu')
        self.assertEqual(result.header.frame_id, 'drone0/imu_flu')
        self.assertAlmostEqual(result.angular_velocity.y, 2., places=5)
        self.assertAlmostEqual(result.angular_velocity.z, -3., places=5)
        self.assertAlmostEqual(result.linear_acceleration.z, 9.81, places=5)

    def test_invalid_windows_are_rejected(self):
        for field in ('delta_angle_dt', 'delta_velocity_dt', 'timestamp_sample'):
            with self.subTest(field=field):
                source = self.sample()
                setattr(source, field, 0)
                with self.assertRaises(ValueError):
                    adapter.convert_imu(source)
        for field in ('delta_angle_clipping', 'delta_velocity_clipping'):
            source = self.sample()
            setattr(source, field, 1)
            with self.assertRaises(ValueError):
                adapter.convert_imu(source)

    def test_nonfinite_and_negative_output_timestamp_rejected(self):
        source = self.sample()
        source.delta_angle = [float('nan'), 0., 0.]
        with self.assertRaises(ValueError):
            adapter.convert_imu(source)
        with self.assertRaises(ValueError):
            adapter.convert_imu(self.sample(), time_offset_ns=-100_000_000_000)

    def test_clock_reset_is_preserved(self):
        adapter.convert_imu(self.sample())
        source = self.sample()
        source.timestamp_sample = 1000
        result = adapter.convert_imu(source)
        self.assertEqual(result.header.stamp.sec, 0)
        self.assertEqual(result.header.stamp.nanosec, 1_000_000)

    def test_cli_accepts_topics_namespace_and_ros_arguments(self):
        result = adapter.parse_arguments([
            'adapter', '--in', '/drone0/fmu/out/vehicle_imu', '--out', 'sensors/imu_px4',
            '--namespace', 'drone0', '--axes', 'flu', '--time-offset', '-0.1',
            '--ros-args', '-p', 'use_sim_time:=true', '-r', '__node:=custom_imu',
        ])
        self.assertEqual(result.input_topic, '/drone0/fmu/out/vehicle_imu')
        self.assertEqual(result.output_topic, 'sensors/imu_px4')
        self.assertEqual(result.namespace, 'drone0')
        self.assertEqual(result.axes, 'flu')
        self.assertEqual(result.time_offset, -0.1)


if __name__ == '__main__':
    unittest.main()
