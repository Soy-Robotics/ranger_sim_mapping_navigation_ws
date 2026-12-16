import os.path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition

from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    cfg_dir = LaunchConfiguration('config_path').perform(context)
    cfg_file = LaunchConfiguration('config_file').perform(context)
    cfg_path = os.path.join(cfg_dir, cfg_file)

    # 节点参数：先用 yaml，再用命令行给出的覆盖项
    overrides = {
        'use_sim_time': LaunchConfiguration('use_sim_time').perform(context).lower() == 'true',
    }

    # PCD 保存位置/文件名：只有显式传入时才覆盖 yaml 里的 pcd_save.* 配置
    save_dir = LaunchConfiguration('save_dir').perform(context)
    save_file = LaunchConfiguration('save_file').perform(context)
    if save_dir:
        overrides['pcd_save.save_dir'] = save_dir
    if save_file:
        overrides['pcd_save.file_name'] = save_file

    # /map_save 服务另存时的目标文件（可选，不填则与退出时保存的目标一致）
    map_file = LaunchConfiguration('map_file').perform(context)
    if map_file:
        overrides['map_file_path'] = map_file

    fast_lio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        parameters=[cfg_path, overrides],
        output='screen'
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_cfg')],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    return [fast_lio_node, rviz_node]


def generate_launch_description():
    package_path = get_package_share_directory('fast_lio')
    default_config_path = os.path.join(package_path, 'config')
    default_rviz_config_path = os.path.join(
        package_path, 'rviz', 'fastlio.rviz')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=default_config_path,
        description='Yaml config file path'
    )
    decalre_config_file_cmd = DeclareLaunchArgument(
        'config_file', default_value='mid360.yaml',
        description='Config file'
    )
    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Use RViz to monitor results'
    )
    declare_rviz_config_path_cmd = DeclareLaunchArgument(
        'rviz_cfg', default_value=default_rviz_config_path,
        description='RViz config file path'
    )
    declare_save_dir_cmd = DeclareLaunchArgument(
        'save_dir', default_value='',
        description='PCD output directory (e.g. /home/nvidia/maps); empty = value in yaml / <fast_lio>/PCD'
    )
    declare_save_file_cmd = DeclareLaunchArgument(
        'save_file', default_value='',
        description='PCD output file name, or an absolute path (e.g. /home/nvidia/maps/room1.pcd); empty = value in yaml'
    )
    declare_map_file_cmd = DeclareLaunchArgument(
        'map_file', default_value='',
        description='Output file for the /map_save service; empty = same as save_dir/save_file'
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(decalre_config_file_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_path_cmd)
    ld.add_action(declare_save_dir_cmd)
    ld.add_action(declare_save_file_cmd)
    ld.add_action(declare_map_file_cmd)
    ld.add_action(OpaqueFunction(function=launch_setup))

    return ld
