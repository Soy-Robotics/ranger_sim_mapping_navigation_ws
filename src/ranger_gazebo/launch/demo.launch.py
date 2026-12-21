"""One process group for Gazebo + mapping or navigation + optional RViz."""
import atexit
import tempfile
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ranger_gazebo.speed import PROFILES
from ranger_gazebo.maps import checked_map, require_sim, fit_nav_view


def setup(context):
    require_sim()
    mode = LaunchConfiguration('mode').perform(context)
    share = Path(get_package_share_directory('ranger_gazebo'))
    stack = Path(get_package_share_directory('ranger_ros2'))
    pcd = Path(LaunchConfiguration('pcd').perform(context))

    def include(package, filename, **args):
        source = Path(get_package_share_directory(package)) / 'launch' / filename
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(source)),
                                        launch_arguments=args.items())

    view = share / 'config' / (mode + '.rviz')
    preview = []
    if mode == 'mapping':
        preview.append(Node(package='ranger_sim_support', executable='map_preview',
                            parameters=[{'use_sim_time': True}],
                            condition=IfCondition(LaunchConfiguration('show_rviz'))))
        if not pcd.is_absolute() or pcd.suffix != '.pcd' or pcd.exists():
            raise ValueError('Specify a new absolute pcd:=... path')
        pcd.parent.mkdir(parents=True, exist_ok=True)
        nodes = include('ranger_upper_self_filter', 'mapping_sim.launch.py', rviz='false',
                        save_dir=str(pcd.parent), save_file=pcd.name)
    else:
        path = checked_map(LaunchConfiguration('map').perform(context))
        tmp = tempfile.TemporaryDirectory(prefix='ranger_view_')
        atexit.register(tmp.cleanup)
        view = fit_nav_view(view, path, Path(tmp.name) / 'nav.rviz')
        nodes = include('ranger_gazebo', 'nav2_sim.launch.py', map=str(path),
                        speed=LaunchConfiguration('speed').perform(context))

    rviz = Node(package='rviz2', executable='rviz2', parameters=[{'use_sim_time': True}],
                arguments=['-d', str(view)],
                condition=IfCondition(LaunchConfiguration('show_rviz')))
    return [
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
                               str(stack / 'config/fastdds_cloud.xml')),
        include('ranger_gazebo', 'gazebo_sim.launch.py'),
        nodes, *preview, rviz,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', choices=['mapping', 'nav']),
        DeclareLaunchArgument('scene', default_value='loop_corridor',
                              choices=['loop_corridor', 'high_speed_corridor', 'mapping_test']),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('show_rviz', default_value='true'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('pcd', default_value=''),
        DeclareLaunchArgument('speed', default_value='default', choices=PROFILES),
        OpaqueFunction(function=setup),
    ])
