from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "port": ("can2", str),
        "read_only": ("true", bool),
        "publish_odom_tf": ("true", bool),
        "allow_ackermann_arcs": ("false", bool),
        "max_nav_forward_speed": ("0.0", float),
        "parallel_translation": ("false", bool),
    }
    arguments = [
        DeclareLaunchArgument(name, default_value=default)
        for name, (default, _) in defaults.items()
    ]
    arguments.append(DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel"))
    parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=value_type)
        for name, (_, value_type) in defaults.items()
    }
    driver = Node(
        package="ranger_ros2",
        executable="ranger_node",
        name="ranger_node",
        output="screen",
        parameters=[parameters],
        remappings=[("/cmd_vel", LaunchConfiguration("cmd_vel_topic"))],
    )
    return LaunchDescription(arguments + [driver])
