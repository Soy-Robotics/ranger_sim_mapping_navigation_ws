"""Run stock Humble Nav2 with the simulated robot's footprint and laser topics."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
from ranger_gazebo.maps import DEFAULT_MAP, checked_map, require_sim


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

    def scan(name, topic, low):
        return node('pointcloud_to_laserscan', 'pointcloud_to_laserscan_node',
                    name=name, remappings=[('cloud_in', '/ouster/points_filtered'),
                                            ('scan', topic)],
                    params=dict(target_frame='os_lidar', min_height=low,
                                max_height=0.147, angle_min=-3.14159,
                                angle_max=3.14159, angle_increment=0.006136,
                                scan_time=0.1, range_min=0.4, range_max=30.0, use_inf=True))

    return [
        node('ranger_gazebo', 'sim_pose_odometry'),
        node('ranger_gazebo', 'sim_trace'),
        node('ranger_upper_self_filter', 'sim_cloud_fields'),
        node('ranger_upper_self_filter', 'self_filter', name='ranger_upper_self_filter',
             params=dict(input_topic='/sim/ouster/points', output_topic='/ouster/points_filtered',
                         frame_id='os_lidar', tolerance_m=0.075, navigation_slice=False)),
        scan('pointcloud_to_laserscan', '/scan', -0.593),
        scan('localization_scan', '/scan_localization', -0.153),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav2 / 'launch/bringup_launch.py')),
            launch_arguments={'map': str(path), 'params_file': params, 'use_sim_time': 'true',
                              'slam': 'False', 'autostart': 'true', 'use_composition': 'False'}.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(DEFAULT_MAP)),
        OpaqueFunction(function=setup),
    ])
