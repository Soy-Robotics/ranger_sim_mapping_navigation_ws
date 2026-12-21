"""Use the installed Ranger stack without starting CAN or the Ouster driver."""
import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
from ranger_gazebo.speed import PROFILES, configure
from ranger_gazebo.maps import DEFAULT_MAP, checked_map, require_sim


def setup(context):
    require_sim()
    path = checked_map(LaunchConfiguration('map').perform(context))
    config = Path(get_package_share_directory('ranger_ros2')) / 'config'
    bringup = Path(get_package_share_directory('nav2_bringup')) / 'launch/bringup_launch.py'
    lib = str(Path(get_package_prefix('ranger_sim_support')) / 'lib')
    # Keep the Ranger planner, critics and BT XML. Override simulation-specific values.
    params = RewrittenYaml(
        source_file=str(config / 'nav2_real.yaml'),
        param_rewrites={'use_sim_time': 'true', 'bt_loop_duration': '20',
            'default_nav_to_pose_bt_xml': str(config / 'navigate_to_pose_w_replanning_and_recovery.xml'),
            'default_nav_through_poses_bt_xml': str(config / 'navigate_through_poses_w_replanning_and_recovery.xml'),
                        # Leave margin for settling after Nav2 success.
                        'xy_goal_tolerance': '0.032', 'vtheta_samples': '61',
                        # Gazebo world poses have no wheel slip noise. Include far corridor returns.
                        'amcl.ros__parameters.transform_tolerance': '0.35',
                        'alpha1': '0.003', 'alpha2': '0.003', 'alpha3': '0.003',
                        'alpha4': '0.003', 'alpha5': '0.003', 'laser_max_range': '20.0',
                        'yaw_goal_tolerance': str(math.radians(0.50))},
        convert_types=True).perform(context)

    # RewrittenYaml produces a private launch-time file. Only change that file.
    text = Path(params).read_text()
    text = configure(text, LaunchConfiguration('speed').perform(context))
    if text.count('ranger_navigation_ready_bt_node') != 1:
        raise RuntimeError('Unexpected Ranger BT configuration')
    Path(params).write_text(text.replace('ranger_navigation_ready_bt_node', 'ranger_sim_bt'))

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
        SetEnvironmentVariable('LD_LIBRARY_PATH', lib + ':' + os.getenv('LD_LIBRARY_PATH', '')),
        node('ranger_gazebo', 'sim_pose_odometry'),
        node('ranger_gazebo', 'sim_trace'),
        node('ranger_upper_self_filter', 'sim_cloud_fields'),
        node('ranger_upper_self_filter', 'self_filter', name='ranger_upper_self_filter',
             params=dict(input_topic='/sim/ouster/points', output_topic='/ouster/points_filtered',
                         frame_id='os_lidar', tolerance_m=0.075, navigation_slice=False)),
        scan('pointcloud_to_laserscan', '/scan', -0.593),
        scan('localization_scan', '/scan_localization', -0.153),
        node('ranger_ros2', 'obstacle_scan'),
        node('ranger_ros2', 'follow_guard.py', respawn=True, respawn_delay=1.0),
        node('ranger_ros2', 'navigation_check.py',
             remappings=[('/ranger/status', '/sim/chassis_status')]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup)),
            launch_arguments={'map': str(path), 'params_file': params, 'use_sim_time': 'true',
                              'slam': 'False', 'autostart': 'true', 'use_composition': 'False'}.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(DEFAULT_MAP)),
        DeclareLaunchArgument('speed', default_value='default', choices=PROFILES),
        OpaqueFunction(function=setup),
    ])
