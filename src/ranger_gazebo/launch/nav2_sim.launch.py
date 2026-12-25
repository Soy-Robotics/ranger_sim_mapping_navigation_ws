"""Run stock Humble Nav2 with the simulated robot's footprint and laser topics."""
from pathlib import Path
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
from ranger_gazebo.maps import default_map, checked_map, require_sim


def setup(context):
    require_sim()
    path = checked_map(LaunchConfiguration('map').perform(context))
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    params = RewrittenYaml(
        source_file=str(nav2 / 'params/nav2_params.yaml'),
        param_rewrites={'robot_radius': '0.48', 'scan_topic': '/scan_localization'},
        convert_types=True,
    )

    def node(pkg, exe, **kwargs):
        return Node(package=pkg, executable=exe, output='screen',
                    parameters=[dict(use_sim_time=True, **kwargs.pop('params', {}))],
                    **kwargs)

    kind = os.getenv('RANGER_LIDAR', 'ouster')
    mid = kind == 'mid360'
    if kind == 'fairy':
        cloud, frame, cloud_nodes = '/fairy96/points', 'fairy96_link', []
    elif mid:
        cloud, frame = '/livox/points_filtered', 'mid360_lidar'
        cloud_nodes = [node('livox_mid360_sim', 'custom_to_cloud')]
    else:
        cloud, frame = '/ouster/points_filtered', 'os_lidar'
        cloud_nodes = [
            node('ranger_upper_self_filter', 'self_filter', name='ranger_upper_self_filter',
                 params=dict(input_topic='/ouster/points', output_topic=cloud,
                             frame_id=frame, tolerance_m=0.075, navigation_slice=False,
                             os1_rev8=(kind == "ouster_rev8")))]

    def scan(name, topic, low):
        return node('pointcloud_to_laserscan', 'pointcloud_to_laserscan_node',
                    name=name, remappings=[('cloud_in', cloud),
                                            ('scan', topic)],
                    params=dict(target_frame=frame, min_height=low,
                                max_height=0.137 if mid else 0.147, angle_min=-3.14159,
                                angle_max=3.14159, angle_increment=0.00629 if mid else 0.006136,
                                scan_time=0.1, range_min=0.4, range_max=30.0, use_inf=True))

    return [
        node('ranger_gazebo', 'sim_pose_odometry'),
        node('ranger_gazebo', 'sim_trace'),
        *cloud_nodes,
        scan('pointcloud_to_laserscan', '/scan', -0.604 if mid else -0.593),
        scan('localization_scan', '/scan_localization', -0.153),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav2 / 'launch/bringup_launch.py')),
            launch_arguments={'map': str(path), 'params_file': params, 'use_sim_time': 'true',
                              'slam': 'False', 'autostart': 'true', 'use_composition': 'False'}.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(default_map(os.getenv('RANGER_LIDAR', 'ouster')))),
        OpaqueFunction(function=setup),
    ])
