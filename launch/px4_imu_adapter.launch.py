"""Launch the PX4 VehicleImu to sensor_msgs/Imu adapter."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('in', default_value='fmu/out/vehicle_imu',
                              description='Input VehicleImu topic'),
        DeclareLaunchArgument('out', default_value='sensors/imu_px4',
                              description='Output sensor_msgs/Imu topic'),
        DeclareLaunchArgument('namespace', default_value='', description='Vehicle namespace'),
        DeclareLaunchArgument('frame_id', default_value='imu', description='Output TF frame'),
        DeclareLaunchArgument('axes', default_value='frd', choices=['frd', 'flu'],
                              description='Output axes; extrinsics must use the same convention'),
        DeclareLaunchArgument('time_offset', default_value='0.0',
                              description='Fixed seconds added to PX4 sample timestamps'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use /clock for node time; sample timestamps are preserved'),
    ]
    adapter = Node(
        package='project_pegasus_isaac_sim',
        executable='px4_imu_adapter.py',
        output='screen',
        arguments=[
            '--in', LaunchConfiguration('in'),
            '--out', LaunchConfiguration('out'),
            '--frame-id', LaunchConfiguration('frame_id'),
            '--axes', LaunchConfiguration('axes'),
            '--time-offset', LaunchConfiguration('time_offset'),
        ],
        # Let launch set the namespace once, using the normal ROS remapping.
        namespace=LaunchConfiguration('namespace'),
        parameters=[{'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
    )
    return LaunchDescription([*arguments, adapter])
