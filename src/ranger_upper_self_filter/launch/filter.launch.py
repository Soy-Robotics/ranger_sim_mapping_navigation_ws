from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        'input_topic': '/ouster/points',
        'output_topic': '/ouster/points_filtered',
        'frame_id': 'os_lidar',
        'tolerance_m': '0.02',
    }
    parameters = {
        name: ParameterValue(
            LaunchConfiguration(name), value_type=float if name == 'tolerance_m' else str
        )
        for name in defaults
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default) for name, default in defaults.items()],
        Node(package='ranger_upper_self_filter', executable='self_filter',
             output='screen', parameters=[parameters]),
    ])

