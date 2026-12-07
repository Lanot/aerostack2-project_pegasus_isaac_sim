"""Project-local sensor publication adapter for the installed Isaac Sim 6.x API.

Import only after SimulationApp and isaacsim.ros2.bridge are enabled.
"""
import omni.graph.core as og
import omni.replicator.core as rep
from rangefinder import SENSOR_TYPE
from pegasus.simulator.logic.backends.ros2_backend import ROS2Backend


class IsaacSim6ROS2Backend(ROS2Backend):
    """Keep Pegasus scheduling but let current helper nodes build sensor writers.

    The older backend reshapes CameraInfo lists as NumPy arrays and manually
    controls a legacy IsaacSimulationGate. The helper nodes own these details
    and derive calibration directly from the render product in Isaac Sim 6.
    """

    def __init__(self, vehicle_id, num_rotors=4, config=None):
        config = dict(config or {})
        self._exact_namespace = config.get('namespace_exact')
        self._range_publishers = {}
        super().__init__(vehicle_id=vehicle_id, num_rotors=num_rotors, config=config)

        from rclpy.parameter import Parameter

        result, = self.node.set_parameters([Parameter('use_sim_time', value=True)])
        if not result.successful:
            raise RuntimeError(f'Cannot enable ROS simulation time: {result.reason}')

    # @staticmethod
    # def _simulation_stamp():
    #     """Read physics time, not the last /clock sample received over DDS.
    #
    #     /clock is published on render ticks, which can be slower than the IMU.
    #     Its cached value would give several physics samples the same stamp.
    #     """
    #     from builtin_interfaces.msg import Time
    #     from isaacsim.core.simulation_manager import SimulationManager
    #
    #     nanoseconds = round(SimulationManager.get_simulation_time() * 1_000_000_000)
    #     seconds, nanoseconds = divmod(nanoseconds, 1_000_000_000)
    #     return Time(sec=seconds, nanosec=nanoseconds)
    #
    # def update_imu_data(self, data):
    #     from sensor_msgs.msg import Imu
    #
    #     msg = Imu()
    #     msg.header.stamp = self._simulation_stamp()
    #     msg.header.frame_id = self._namespace + '_base_link_frd'
    #     msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = (
    #         float(value) for value in data['angular_velocity'])
    #     msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = (
    #         float(value) for value in data['linear_acceleration'])
    #     self.imu_pub.publish(msg)
    #
    # def update_gps_data(self, data):
    #     from geometry_msgs.msg import TwistStamped
    #     from sensor_msgs.msg import NavSatFix, NavSatStatus
    #
    #     msg, velocity = NavSatFix(), TwistStamped()
    #     msg.header.stamp = self._simulation_stamp()
    #     msg.header.frame_id = 'map_ned'
    #     velocity.header.stamp = msg.header.stamp
    #     velocity.header.frame_id = msg.header.frame_id
    #     msg.status.status = NavSatStatus.STATUS_FIX
    #     msg.status.service = NavSatStatus.SERVICE_GPS
    #     msg.latitude, msg.longitude, msg.altitude = (
    #         float(data[key]) for key in ('latitude', 'longitude', 'altitude'))
    #     velocity.twist.linear.x, velocity.twist.linear.y, velocity.twist.linear.z = (
    #         float(data[key]) for key in ('velocity_north', 'velocity_east', 'velocity_down'))
    #     self.gps_pub.publish(msg)
    #     self.gps_vel_pub.publish(velocity)
    #
    # def update_mag_data(self, data):
    #     from sensor_msgs.msg import MagneticField
    #
    #     msg = MagneticField()
    #     msg.header.stamp = self._simulation_stamp()
    #     msg.header.frame_id = 'base_link_frd'
    #     msg.magnetic_field.x, msg.magnetic_field.y, msg.magnetic_field.z = (
    #         float(value) for value in data['magnetic_field'])
    #     self.mag_pub.publish(msg)

    def update_sensor(self, sensor_type, data):
        if sensor_type != SENSOR_TYPE:
            return super().update_sensor(sensor_type, data)

        if not self._pub_sensors:
            return

        from sensor_msgs.msg import Range
        from rclpy.qos import qos_profile_sensor_data

        name = data['model_name']
        namespace = self._exact_namespace or self._namespace + str(self._id)
        if name not in self._range_publishers:
            topic = f'/{namespace.strip("/")}/{name}/range'
            self._range_publishers[name] = self.node.create_publisher(Range, topic, qos_profile_sensor_data)

        msg = Range()
        ms = data['time_boot_ms']
        msg.header.stamp.sec, msg.header.stamp.nanosec = ms // 1000, (ms % 1000) * 1000000
        msg.header.frame_id = f'{namespace.strip("/")}/{name}'
        msg.radiation_type = Range.INFRARED
        msg.field_of_view = float(data['horizontal_fov'])
        msg.min_range, msg.max_range = data['min_distance'] * 0.01, data['max_distance'] * 0.01
        msg.range = data['range_m']

        self._range_publishers[name].publish(msg)

    def initialize_publishers(self, config):
        if self._exact_namespace is None:
            return super().initialize_publishers(config)

        namespace, vehicle_id = self._namespace, self._id
        try:
            # Parent constructs topic names by concatenating namespace and ID.
            # Keep the numeric node ID, but use the exact model_name for topics.
            self._namespace, self._id = self._exact_namespace, ''
            return super().initialize_publishers(config)
        finally:
            self._namespace, self._id = namespace, vehicle_id

    def _sensor_graph(self, data, name, render_product, helpers):
        keys = og.Controller.Keys
        nodes = [('Tick', 'omni.graph.action.OnPlaybackTick')]
        connections = []
        values = []

        for node, node_type, topic, output_type in helpers:
            nodes.append((node, 'isaacsim.ros2.bridge.' + node_type))
            connections.append(('Tick.outputs:tick', node + '.inputs:execIn'))

            values.extend([
                (node + '.inputs:renderProductPath', render_product),
                (node + '.inputs:nodeNamespace', getattr(self, '_exact_namespace', None) or self._namespace + str(self._id)),
                (node + '.inputs:frameId', name),
                (node + '.inputs:topicName', topic),
                (node + '.inputs:useSystemTime', False),
            ])

            if output_type is not None:
                values.append((node + '.inputs:type', output_type))

        return og.Controller.edit(
            {'graph_path': data['stage_prim_path'] + '/ROS2Publish',
             'evaluator_name': 'execution'},
            {keys.CREATE_NODES: nodes, keys.CONNECT: connections, keys.SET_VALUES: values},
        )

    def add_monocular_camera_writter(self, data):
        name = data['camera_name']
        helpers = [
            ('RGB', 'ROS2CameraHelper', name + '/color/image_raw', 'rgb'),
            ('Info', 'ROS2CameraInfoHelper', name + '/color/camera_info', None),
        ]

        if data.get('depth', False):
            helpers.append(('Depth', 'ROS2CameraHelper', name + '/depth', 'depth'))

        graph = self._sensor_graph(data, name, data['camera']._render_product_path, helpers)

        self.graphical_sensors_writers[name] = [graph]

    def add_lidar_writter(self, data):
        name = data['lidar_name']
        product = rep.create.render_product(data['stage_prim_path'], (1, 1), name=name)

        graph = self._sensor_graph(data, name, product.path, [
            ('Points', 'ROS2RtxLidarHelper', name + '/pointcloud', 'point_cloud'),
            ('Scan', 'ROS2RtxLidarHelper', name + '/laserscan', 'laser_scan'),
        ])

        # Retain the render product for the lifetime of the backend.
        self.graphical_sensors_writers[name] = [graph, product]
