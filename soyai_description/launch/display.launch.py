from pathlib import Path
import math

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


PACKAGE = "soyai_description"
MODEL_ARGUMENTS = {
    "mount_x": ("0.0", "Mount position forward of base_link, in metres"),
    "mount_y": ("0.0", "Mount position left of base_link, in metres"),
    "mount_z": ("0.025", "Mount height above base_link, in metres"),
    "mount_roll": ("0.0", "Mount roll in radians"),
    "mount_pitch": ("0.0", "Mount pitch in radians"),
    "mount_yaw": ("0.0", "Mount yaw in radians"),
    "payload_mass_kg": ("10.0", "Upper assembly mass in kg"),
}


def launch_nodes(context):
    share = Path(get_package_share_directory(PACKAGE))
    mappings = {name: LaunchConfiguration(name).perform(context) for name in MODEL_ARGUMENTS}
    if not all(math.isfinite(float(value)) for value in mappings.values()):
        raise ValueError("Mount pose and payload mass must be finite")
    if float(mappings["payload_mass_kg"]) <= 0.0:
        raise ValueError("Payload mass must be greater than zero")

    for key in ("lidar", "upper", "lidar_xyz", "lidar_rpy"):
        mappings[key] = LaunchConfiguration(key).perform(context)
    for key in ("lidar_xyz", "lidar_rpy"):
        values = mappings[key].split()
        if len(values) != 3 or not all(math.isfinite(float(v)) for v in values):
            raise ValueError(f"{key} requires three finite numbers")
    description = xacro.process_file(
        str(share / "urdf" / "soyai.urdf.xacro"), mappings=mappings
    ).toxml()
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": description}],
        ),
        Node(package="joint_state_publisher", executable="joint_state_publisher"),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", str(share / "viz" / "viz_soyai.rviz")],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(name, default_value=default, description=help_text)
        for name, (default, help_text) in MODEL_ARGUMENTS.items()
    ]
    arguments.append(DeclareLaunchArgument("lidar", default_value="ouster", choices=["ouster","ouster_rev8","mid360","fairy","none"]))
    arguments.append(DeclareLaunchArgument("upper", default_value="true", choices=["true", "false"]))
    arguments.append(DeclareLaunchArgument("lidar_xyz", default_value="0.20688 0 0.3117079"))
    arguments.append(DeclareLaunchArgument("lidar_rpy", default_value="0 0 0"))
    arguments.append(DeclareLaunchArgument("rviz", default_value="true"))
    return LaunchDescription([*arguments, OpaqueFunction(function=launch_nodes)])
