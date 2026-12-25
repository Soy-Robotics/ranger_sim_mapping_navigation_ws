import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, RosTimer, SetUseSimTime
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    share = Path(get_package_share_directory('ranger_upper_self_filter'))
    use_sim_time = {'use_sim_time': True}
    kind = os.getenv('RANGER_LIDAR', 'ouster')
    filter_node = Node(
        package='ranger_upper_self_filter',
        executable='self_filter',
        name='ranger_upper_self_filter',
        parameters=[use_sim_time, {
            'input_topic': '/ouster/points',
            'output_topic': '/ouster/points_filtered',
            'tolerance_m': 0.075,
            'frame_id': 'os_lidar',
            'os1_rev8': kind == 'ouster_rev8',
        }],
        output='screen')
    config = {'mid360': 'mid360.yaml', 'ouster': 'os1_128_filtered.yaml', 'ouster_rev8': 'os1_rev8.yaml', 'fairy': 'fairy96.yaml'}[kind]
    clouds = [] if kind not in ("ouster", "ouster_rev8") else [
        filter_node, Node(package='ouster_os1_sim', executable='os1_fastlio',
                          parameters=[use_sim_time, {'os1_rev8': kind == 'ouster_rev8'}], output='screen')]
    mapping = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        remappings=[] if kind not in ("ouster", "ouster_rev8") else [
            ('/ouster/points_filtered','/sim/ouster/fastlio'),
            ('/ouster/imu','/sim/ouster/imu_fastlio')],
        parameters=[str(share / 'config' / config), use_sim_time, {
            'map_file_path': ParameterValue(LaunchConfiguration('map_file'), value_type=str),
        }],
        output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('map_file', description='Absolute PCD path for /map_save'),
        *clouds,
        # Ignore IMU impulses while the vehicle settles from its spawn height.
        SetUseSimTime(True),
        RosTimer(period=2.0, actions=[mapping]),
    ])
