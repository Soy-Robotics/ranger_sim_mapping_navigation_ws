import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    rviz_config = os.path.join(get_package_share_directory('ranger_gazebo'),
                               'config', 'nav2_ranger.rviz')
    nav2_launch = os.path.join(get_package_share_directory('nav2_bringup'),
                               'launch', 'rviz_launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={'rviz_config': rviz_config,
                              'use_sim_time': 'true'}.items()),
    ])
