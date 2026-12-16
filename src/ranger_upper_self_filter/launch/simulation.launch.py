from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = 'ranger_upper_self_filter'
    return LaunchDescription([
        Node(package=pkg, executable='sim_scan', output='screen'),
        Node(package=pkg, executable='self_filter', output='screen', parameters=[{
            'input_topic': '/sim/ouster/points',
            'output_topic': '/sim/ouster/points_filtered',
            'frame_id': 'ranger_os1_model_lidar',
        }]),
    ])

