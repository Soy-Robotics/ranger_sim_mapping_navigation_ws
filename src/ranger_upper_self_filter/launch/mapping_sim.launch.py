from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    fast_lio_share = Path(get_package_share_directory('fast_lio'))
    fast_lio_launch = fast_lio_share / 'launch' / 'mapping.launch.py'
    rviz = LaunchConfiguration('rviz')
    save_file = LaunchConfiguration('save_file')
    save_dir = LaunchConfiguration('save_dir')
    map_file = LaunchConfiguration('map_file')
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
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(fast_lio_launch)),
        launch_arguments={
            'config_path': str(fast_lio_share / 'config'),
            'config_file': 'os1_128_filtered.yaml',
            'use_sim_time': 'true',
            'rviz': rviz,
            'save_file': save_file,
            'save_dir': save_dir,
            'map_file': map_file,
        }.items())
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('save_file', default_value=''),
        DeclareLaunchArgument('save_dir', default_value=''),
        DeclareLaunchArgument('map_file', default_value=''),
        fields,
        filter_node,
        mapping,
    ])
