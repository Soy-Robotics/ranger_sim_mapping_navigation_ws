from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    share = Path(get_package_share_directory('ranger_upper_self_filter'))
    use_sim_time = {'use_sim_time': True}
    fields = Node(
        package='ranger_upper_self_filter',
        executable='sim_cloud_fields',
        name='sim_ouster_cloud_fields',
        parameters=[use_sim_time, {
            'input_topic': '/ouster/points',
            'output_topic': '/sim/ouster/points',
            'frame_id': 'os_lidar',
            'scan_period': 0.1,
        }],
        output='screen')
    filter_node = Node(
        package='ranger_upper_self_filter',
        executable='self_filter',
        name='ranger_upper_self_filter',
        parameters=[use_sim_time, {
            'input_topic': '/sim/ouster/points',
            'output_topic': '/ouster/points_filtered',
            'tolerance_m': 0.075,
            'frame_id': 'os_lidar',
        }],
        output='screen')
    mapping = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        parameters=[str(share / 'config/os1_128_filtered.yaml'), use_sim_time, {
            'map_file_path': ParameterValue(LaunchConfiguration('map_file'), value_type=str),
        }],
        output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('map_file', description='Absolute PCD path for /map_save'),
        fields,
        filter_node,
        mapping,
    ])
