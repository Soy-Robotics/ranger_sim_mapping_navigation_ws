"""Equivalent of ros2 run bag_to_gazebo convert, with launch arguments."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import ExecutableInPackage


def build(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    exe = ExecutableInPackage(package='bag_to_gazebo',executable='convert')
    cmd = [exe, value('bag'), '--output',value('output')]
    if value('name'):
        cmd += ['--name',value('name')]
    if value('preview') == 'true':
        cmd.append('--preview')
    return [ExecuteProcess(cmd=cmd,output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag'),
        DeclareLaunchArgument('output',default_value='scenes'),
        DeclareLaunchArgument('name',default_value=''),
        DeclareLaunchArgument('preview',default_value='false',choices=['true','false']),
        OpaqueFunction(function=build)
    ])
