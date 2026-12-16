import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    cfg_path = LaunchConfiguration('pcd2pgm_config').perform(context)

    overrides = {}
    pcd_path = LaunchConfiguration('pcd_path').perform(context)
    output_dir = LaunchConfiguration('output_dir').perform(context)
    save_map_name = LaunchConfiguration('save_map_name').perform(context)
    if pcd_path:
        overrides['pcd_path'] = pcd_path
    if output_dir:
        overrides['output_dir'] = output_dir
    if save_map_name:
        overrides['save_map_name'] = save_map_name

    params = [cfg_path]
    if overrides:
        params.append(overrides)

    node = Node(
        package='pcd2pgm',
        executable='pcd2pgm_node',
        name='pcd2pgm_node',
        output='screen',
        parameters=params
    )
    return [node]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('pcd2pgm'),
        'config',
        'config_os1_128.yaml'
    )

    ld = LaunchDescription()
    ld.add_action(DeclareLaunchArgument(
        'pcd2pgm_config', default_value=default_config,
        description='Yaml config file (all parameters)'))
    ld.add_action(DeclareLaunchArgument(
        'pcd_path', default_value='',
        description='Input PCD file (absolute or relative to cwd); empty = value in yaml'))
    ld.add_action(DeclareLaunchArgument(
        'output_dir', default_value='',
        description='Output directory for <save_map_name>.pgm/.yaml; empty = value in yaml'))
    ld.add_action(DeclareLaunchArgument(
        'save_map_name', default_value='',
        description='Output map base name (without .pgm/.yaml) or absolute path; empty = value in yaml'))
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
