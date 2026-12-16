import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg = get_package_share_directory('ranger_gazebo')
    nav = get_package_share_directory('nav2_bringup')
    map_yaml = '/home/nvidia/navigation_controller_ws_ros2/maps/ring_corridor_2d/ring_corridor.yaml'
    params = os.path.join(pkg, 'config', 'nav2_ring_corridor.yaml')
    return LaunchDescription([
        Node(package='ranger_gazebo', executable='sim_pose_odometry',
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='ranger_upper_self_filter', executable='self_filter',
             name='ranger_upper_self_filter', output='screen',
             parameters=[{'input_topic': '/ouster/points',
                          'output_topic': '/ouster/points_filtered',
                          'frame_id': 'os_lidar', 'tolerance_m': 0.02,
                          'navigation_slice': True,
                          'slice_min_z': -0.15, 'slice_max_z': 0.15}]),
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
             name='pointcloud_to_laserscan', output='screen',
             remappings=[('cloud_in', '/ouster/points_filtered'), ('scan', '/scan')],
             parameters=[{'use_sim_time': True, 'target_frame': 'os_lidar',
                          'min_height': -0.15, 'max_height': 0.15,
                          'angle_min': -3.14159, 'angle_max': 3.14159,
                          'angle_increment': 0.006136, 'scan_time': 0.1,
                          'range_min': 0.4, 'range_max': 30.0,
                          'use_inf': True}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(nav, 'launch', 'bringup_launch.py')),
            launch_arguments={'map': map_yaml, 'params_file': params,
                              'use_sim_time': 'true', 'slam': 'False',
                              'autostart': 'true', 'use_composition': 'False'}.items()),
    ])
