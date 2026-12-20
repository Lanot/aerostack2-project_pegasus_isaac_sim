"""Project-local sensor publication adapter for the installed Isaac Sim 6.x API.

Import only after SimulationApp and isaacsim.ros2.bridge are enabled.
"""
import omni.graph.core as og
import omni.replicator.core as rep
from .rangefinder import SENSOR_TYPE
from pegasus.simulator.logic.backends.ros2_backend import ROS2Backend

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from isaacsim.core.simulation_manager import SimulationManager

from sensor_msgs.msg import Range
from rclpy.qos import qos_profile_sensor_data

class IsaacSim6ROS2Backend(ROS2Backend):
    """Keep Pegasus scheduling but let current helper nodes build sensor writers.

    The older backend reshapes CameraInfo lists as NumPy arrays and manually
    controls a legacy IsaacSimulationGate. The helper nodes own these details
    and derive calibration directly from the render product in Isaac Sim 6.
    """

    def __init__(self, vehicle_id, num_rotors=4, config=None):
        config = dict(config or {})
        self._exact_namespace = config.get('namespace_exact')
        self._camera_parent_frame = config.get('camera_parent_frame')
        self._range_publishers = {}
        super().__init__(vehicle_id=vehicle_id, num_rotors=num_rotors, config=config)
        self._camera_tf_broadcaster = StaticTransformBroadcaster(self.node)

        from rclpy.parameter import Parameter

        result, = self.node.set_parameters([Parameter('use_sim_time', value=True)])
        if not result.successful:
            raise RuntimeError(f'Cannot enable ROS simulation time: {result.reason}')

    @staticmethod
    def _sim_stamp():
        """Read physics time, not the last /clock sample received over DDS.

        /clock is published on render ticks, which can be slower than the IMU.
        Its cached value would give several physics samples the same stamp.
        """

        nanoseconds = round(SimulationManager.get_simulation_time() * 1_000_000_000)
        seconds, nanoseconds = divmod(nanoseconds, 1_000_000_000)
        return Time(sec=seconds, nanosec=nanoseconds)

    # custom method for inherited overrides
    def _get_new_stamp(self):
        """Return a new timestamp from the ROS node's clock."""
        return self._sim_stamp();
        #return self.node.get_clock().now().to_msg()

    def update_range_data(self, data):
        namespace = self._exact_namespace or self._namespace + str(self._id)

        msg = Range()

        msg.header.stamp = self._get_new_stamp()
        msg.header.frame_id = 'rangefinder'
        msg.radiation_type = Range.INFRARED
        msg.field_of_view = float(data['horizontal_fov'])
        msg.min_range, msg.max_range = data['min_distance'] * 0.01, data['max_distance'] * 0.01
        msg.range = data['range_m']

        self.range_pub.publish(msg)

    def update_sensor(self, sensor_type, data):
        if sensor_type != SENSOR_TYPE:
            return super().update_sensor(sensor_type, data)

        if not self._pub_sensors:
            return

        self.update_range_data(data)

    def initialize_publishers(self, config):
        if self._exact_namespace is None:
            return super().initialize_publishers(config)

        namespace, vehicle_id = self._namespace, self._id

        try:
            # Parent constructs topic names by concatenating namespace and ID.
            # Keep the numeric node ID, but use the exact model_name for topics.
            self._namespace, self._id = self._exact_namespace, ''

            super().initialize_publishers(config)

            if self._pub_sensors:
                if config.get("pub_range", True):
                    self.range_pub = self.node.create_publisher(
                        Range,
                        self._namespace + str(self._id) + "/" + config.get("range_topic", "sensors/range"),
                        qos_profile_sensor_data,
                    )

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

    def _publish_camera_transform(self, data):
        """Attach the image frame to the AS2 body using the actual optical pose.

        Cameras are parented directly below the vehicle body. Isaac returns
        scalar-first quaternions; geometry_msgs uses separate x/y/z/w fields.
        The child name must match both Image and CameraInfo header.frame_id.
        """
        namespace = self._exact_namespace or self._namespace + str(self._id)
        # The legacy ROS-axis conversion passes CUDA tensors to NumPy/SciPy.
        # Read the USD pose without that conversion. ROS optical axes differ
        # from USD by 180 degrees about X: q_ros = q_usd * (w=0, x=1, y=0, z=0).
        position, usd_quaternion = data['camera'].get_local_pose(camera_axes='usd')
        w, x, y, z = (float(value) for value in usd_quaternion)
        quaternion = (-x, w, z, -y)  # scalar-first
        transform = TransformStamped()
        transform.header.stamp = self._get_new_stamp()
        transform.header.frame_id = (
            self._camera_parent_frame or namespace.strip('/') + '/base_link'
        )
        transform.child_frame_id = data['camera_name']
        transform.transform.translation.x = float(position[0])
        transform.transform.translation.y = float(position[1])
        transform.transform.translation.z = float(position[2])
        transform.transform.rotation.w = float(quaternion[0])
        transform.transform.rotation.x = float(quaternion[1])
        transform.transform.rotation.y = float(quaternion[2])
        transform.transform.rotation.z = float(quaternion[3])
        self._camera_tf_broadcaster.sendTransform(transform)
        self.node.get_logger().info(
            f'Camera TF published: {transform.header.frame_id} -> '
            f'{transform.child_frame_id}'
        )

    def add_monocular_camera_writter(self, data):
        self._publish_camera_transform(data)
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
