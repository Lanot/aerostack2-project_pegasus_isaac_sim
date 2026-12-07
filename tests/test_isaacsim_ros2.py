"""Check sensor helper wiring without requiring a running Kit application."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import MagicMock, patch

ROOT = Path(__file__).resolve().parents[1] / 'scripts'


class SensorGraphTests(unittest.TestCase):
    def setUp(self):
        omni = types.ModuleType('omni')
        omni.graph = types.ModuleType('omni.graph')
        omni.graph.core = MagicMock()
        omni.replicator = types.ModuleType('omni.replicator')
        omni.replicator.core = MagicMock()
        backend = types.ModuleType('pegasus.simulator.logic.backends.ros2_backend')
        class FakeBackend:
            def __init__(self, vehicle_id, num_rotors, config):
                self._namespace = config.get('namespace', 'drone')
                self._id = vehicle_id
                self._pub_sensors = config.get('pub_sensors', True)
                self.node = MagicMock()
                self.node.set_parameters.return_value = [
                    types.SimpleNamespace(successful=True, reason='')]
                self.initialize_publishers(config)

            def initialize_publishers(self, config):
                self.captured_topic_namespace = self._namespace + str(self._id)
                for name in ('imu_pub', 'gps_pub', 'gps_vel_pub', 'mag_pub'):
                    setattr(self, name, MagicMock())

            def update_sensor(self, sensor_type, data):
                if self._pub_sensors:
                    callback = {'IMU': self.update_imu_data, 'GPS': self.update_gps_data,
                                'Magnetometer': self.update_mag_data}.get(sensor_type)
                    if callback is not None:
                        callback(data)

        backend.ROS2Backend = FakeBackend
        parameter = types.ModuleType('rclpy.parameter')
        parameter.Parameter = lambda name, value: types.SimpleNamespace(name=name, value=value)
        simulation = types.ModuleType('isaacsim.core.simulation_manager')
        simulation.SimulationManager = MagicMock()
        builtin = types.ModuleType('builtin_interfaces.msg')
        class Time:
            def __init__(self, sec=0, nanosec=0):
                self.sec, self.nanosec = sec, nanosec
        builtin.Time = Time
        sensor_msgs = types.ModuleType('sensor_msgs.msg')
        geometry_msgs = types.ModuleType('geometry_msgs.msg')
        def vector():
            return types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
        def header():
            return types.SimpleNamespace(stamp=Time(), frame_id='')
        sensor_msgs.Imu = lambda: types.SimpleNamespace(
            header=header(), angular_velocity=vector(), linear_acceleration=vector())
        sensor_msgs.MagneticField = lambda: types.SimpleNamespace(
            header=header(), magnetic_field=vector())
        sensor_msgs.NavSatFix = lambda: types.SimpleNamespace(
            header=header(), status=types.SimpleNamespace(status=0, service=0))
        sensor_msgs.NavSatStatus = types.SimpleNamespace(STATUS_FIX=0, SERVICE_GPS=1)
        geometry_msgs.TwistStamped = lambda: types.SimpleNamespace(
            header=header(), twist=types.SimpleNamespace(linear=vector(), angular=vector()))
        modules = {'omni': omni, 'omni.graph': omni.graph,
                   'omni.graph.core': omni.graph.core, 'omni.replicator': omni.replicator,
                   'omni.replicator.core': omni.replicator.core,
                   'pegasus.simulator.logic.backends.ros2_backend': backend,
                   parameter.__name__: parameter, simulation.__name__: simulation,
                   builtin.__name__: builtin, sensor_msgs.__name__: sensor_msgs,
                   geometry_msgs.__name__: geometry_msgs}
        module_patch = patch.dict(sys.modules, modules)
        module_patch.start()
        self.addCleanup(module_patch.stop)
        spec = importlib.util.spec_from_file_location('isaacsim_ros2', ROOT / 'isaacsim_ros2.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.module = module
        self.simulation = simulation.SimulationManager
        self.og = omni.graph.core
        self.rep = omni.replicator.core
        self.backend = module.IsaacSim6ROS2Backend.__new__(module.IsaacSim6ROS2Backend)
        self.backend._namespace = 'drone'
        self.backend._id = 1
        self.backend.graphical_sensors_writers = {}

    def graph_values(self):
        config = self.og.Controller.edit.call_args.args[1]
        return dict(config[self.og.Controller.Keys.SET_VALUES])

    def test_camera_info_comes_from_render_product_and_depth_is_optional(self):
        camera = types.SimpleNamespace(_render_product_path='/Render/Camera')
        data = {'camera_name': 'camera', 'stage_prim_path': '/World/drone/camera',
                'camera': camera}
        self.backend.add_monocular_camera_writter(data)
        values = self.graph_values()
        self.assertEqual(values['Info.inputs:renderProductPath'], '/Render/Camera')
        self.assertEqual(values['RGB.inputs:nodeNamespace'], 'drone1')
        self.assertEqual(values['RGB.inputs:topicName'], 'camera/color/image_raw')
        self.assertFalse(values['RGB.inputs:useSystemTime'])
        self.assertFalse(values['Info.inputs:useSystemTime'])
        self.assertNotIn('Depth.inputs:type', values)
        self.backend.add_monocular_camera_writter(dict(data, depth=True))
        self.assertEqual(self.graph_values()['Depth.inputs:type'], 'depth')
        self.assertIn('camera', self.backend.graphical_sensors_writers)

    def test_arbitrary_drone_name_is_exact_and_numeric_id_is_preserved(self):
        backend = self.module.IsaacSim6ROS2Backend(4, config={'namespace_exact': 'leader'})
        self.assertEqual(backend.captured_topic_namespace, 'leader')
        self.assertEqual(backend._id, 4)

    def test_vehicle_ros_node_enables_simulation_time(self):
        backend = self.module.IsaacSim6ROS2Backend(0)
        parameters = backend.node.set_parameters.call_args.args[0]
        self.assertEqual([(p.name, p.value) for p in parameters], [('use_sim_time', True)])

    def test_rejected_simulation_time_setting_fails_explicitly(self):
        base = self.module.IsaacSim6ROS2Backend.__mro__[1]
        original = base.initialize_publishers
        def reject(instance, config):
            original(instance, config)
            instance.node.set_parameters.return_value = [
                types.SimpleNamespace(successful=False, reason='read-only parameter')]
        with patch.object(base, 'initialize_publishers', reject):
            with self.assertRaisesRegex(RuntimeError, 'read-only parameter'):
                self.module.IsaacSim6ROS2Backend(0)

    def test_imu_uses_physics_time_between_render_clock_updates(self):
        backend = self.module.IsaacSim6ROS2Backend(0)
        # No /clock delivery or wall-clock advancement is needed for these samples.
        self.simulation.get_simulation_time.side_effect = [0.004, 0.008, 0.012]
        data = dict(angular_velocity=[1, 2, 3], linear_acceleration=[4, 5, -9.81])
        for _ in range(3):
            backend.update_sensor('IMU', data)
        messages = [call.args[0] for call in backend.imu_pub.publish.call_args_list]
        self.assertEqual([(m.header.stamp.sec, m.header.stamp.nanosec) for m in messages],
                         [(0, 4_000_000), (0, 8_000_000), (0, 12_000_000)])
        self.assertEqual(messages[-1].angular_velocity.y, 2.0)
        self.assertEqual(messages[-1].linear_acceleration.z, -9.81)
        self.assertEqual(messages[-1].header.frame_id, 'drone_base_link_frd')
        backend.node.get_clock.assert_not_called()

    def test_physics_time_pause_and_reset_are_not_replaced_with_wall_time(self):
        backend = self.module.IsaacSim6ROS2Backend(0)
        self.simulation.get_simulation_time.side_effect = [2.5, 2.5, 0.0, 0.004]
        data = dict(angular_velocity=[0, 0, 0], linear_acceleration=[0, 0, -9.81])
        for _ in range(4):
            backend.update_sensor('IMU', data)
        stamps = [call.args[0].header.stamp for call in backend.imu_pub.publish.call_args_list]
        self.assertEqual([s.sec * 1_000_000_000 + s.nanosec for s in stamps],
                         [2_500_000_000, 2_500_000_000, 0, 4_000_000])
        backend.node.get_clock.assert_not_called()

    def test_gps_fix_and_velocity_share_one_physics_timestamp(self):
        backend = self.module.IsaacSim6ROS2Backend(0)
        # Rounding carries into the next second without producing nanosec=1e9.
        self.simulation.get_simulation_time.return_value = 12.9999999996
        data = dict(latitude=50.5, longitude=30.2, altitude=150,
                    velocity_north=1, velocity_east=2, velocity_down=-3)
        backend.update_sensor('GPS', data)
        fix = backend.gps_pub.publish.call_args.args[0]
        velocity = backend.gps_vel_pub.publish.call_args.args[0]
        self.assertIs(fix.header.stamp, velocity.header.stamp)
        self.assertEqual((fix.header.stamp.sec, fix.header.stamp.nanosec), (13, 0))
        self.assertEqual(fix.header.frame_id, 'map_ned')
        self.assertEqual(velocity.header.frame_id, 'map_ned')
        self.assertEqual((fix.latitude, fix.longitude, fix.altitude), (50.5, 30.2, 150.0))
        self.assertEqual((fix.status.status, fix.status.service), (0, 1))
        self.assertEqual(velocity.twist.linear.z, -3.0)
        self.simulation.get_simulation_time.assert_called_once()
        backend.node.get_clock.assert_not_called()

    def test_magnetometer_uses_physics_timestamp(self):
        backend = self.module.IsaacSim6ROS2Backend(0)
        self.simulation.get_simulation_time.return_value = 12.345678901
        backend.update_sensor('Magnetometer', dict(magnetic_field=[1e-5, 2e-5, 3e-5]))
        msg = backend.mag_pub.publish.call_args.args[0]
        self.assertEqual((msg.header.stamp.sec, msg.header.stamp.nanosec), (12, 345678901))
        self.assertEqual(msg.magnetic_field.y, 2e-5)
        self.assertEqual(msg.header.frame_id, 'base_link_frd')
        backend.node.get_clock.assert_not_called()

    def test_disabled_sensor_publication_does_not_read_physics_clock(self):
        backend = self.module.IsaacSim6ROS2Backend(0, config={'pub_sensors': False})
        backend.update_sensor('IMU', {})
        backend.imu_pub.publish.assert_not_called()
        self.simulation.get_simulation_time.assert_not_called()

    def test_lidar_publishes_both_types_and_retains_render_product(self):
        product = types.SimpleNamespace(path='/Render/Lidar')
        self.rep.create.render_product.return_value = product
        self.backend.add_lidar_writter({
            'lidar_name': 'lidar', 'stage_prim_path': '/World/drone/lidar',
        })
        values = self.graph_values()
        self.assertEqual(values['Points.inputs:type'], 'point_cloud')
        self.assertEqual(values['Scan.inputs:type'], 'laser_scan')
        self.assertFalse(values['Scan.inputs:useSystemTime'])
        self.assertIs(self.backend.graphical_sensors_writers['lidar'][1], product)

    def test_rangefinder_uses_exact_namespace_and_sim_time_without_render_graph(self):
        sensor_msgs = types.ModuleType('sensor_msgs.msg')
        class Range:
            INFRARED = 1
            def __init__(self):
                self.header = types.SimpleNamespace(stamp=types.SimpleNamespace())
        sensor_msgs.Range = Range
        qos = types.ModuleType('rclpy.qos')
        qos.qos_profile_sensor_data = object()
        backend = self.module.IsaacSim6ROS2Backend(2, config={'namespace_exact': 'leader'})
        backend._pub_sensors = True
        backend.node = MagicMock()
        data = dict(model_name='rangefinder', time_boot_ms=1234, min_distance=5,
                    max_distance=4000, horizontal_fov=.0087, range_m=float('inf'))
        with patch.dict(sys.modules, {'sensor_msgs.msg': sensor_msgs, 'rclpy.qos': qos}):
            backend.update_sensor('Rangefinder', data)
            backend.update_sensor('Rangefinder', dict(data, range_m=2.5))
        backend.node.create_publisher.assert_called_once_with(
            Range, '/leader/rangefinder/range', qos.qos_profile_sensor_data)
        publisher = backend.node.create_publisher.return_value
        invalid, valid = [c.args[0] for c in publisher.publish.call_args_list]
        self.assertEqual(invalid.range, float('inf'))
        self.assertEqual(valid.range, 2.5)
        self.assertEqual(valid.header.frame_id, 'leader/rangefinder')
        self.assertEqual(valid.header.stamp.sec, 1)
        self.assertEqual(valid.header.stamp.nanosec, 234000000)
        self.assertEqual(valid.radiation_type, Range.INFRARED)
        self.og.Controller.edit.assert_not_called()


if __name__ == '__main__':
    unittest.main()
