#!/usr/bin/env python3
"""
Ranger Mini V3 四轮四转向仿真建图启动文件。

启动: Gazebo 场景(含机器人) + 桥接 + robot_state_publisher + 运动控制节点。

用法:
  ros2 launch ranger_gazebo gazebo_sim.launch.py
"""

import os
import fcntl
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

MODEL_NAME = 'ranger_mini_v3_upper'
_instance_lock = None


def ensure_single_instance():
    global _instance_lock
    lock_dir = os.environ.get('XDG_RUNTIME_DIR', tempfile.gettempdir())
    lock_path = os.path.join(lock_dir, f'ranger_gazebo_{os.getuid()}.lock')
    _instance_lock = open(lock_path, 'a+')
    try:
        fcntl.flock(_instance_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        raise RuntimeError('Ranger Gazebo is already running; stop it before starting another instance') from exc


def generate_launch_description():
    ensure_single_instance()
    desc_pkg = get_package_share_directory('ranger_mini_v3_upper_description')

    # ---- 1. 启动 Gazebo 场景(含机器人模型) ----
    # 复用 ranger_mapping_test_scene 的 start_scene 脚本(内部已处理 prepare_scene + 渲染路径)
    gazebo = ExecuteProcess(
        cmd=['ros2', 'run', 'ranger_mapping_test_scene', 'start_scene'],
        output='screen',
    )

    # ---- 2. 桥接: 时钟 / 关节状态 / 8 个关节命令 ----
    steering = ['fl_steering_joint', 'fr_steering_joint',
                'rl_steering_joint', 'rr_steering_joint']
    wheels = ['fl_wheel', 'fr_wheel', 'rl_wheel', 'rr_wheel']

    bridge_args = [
        # 时钟 ign -> ROS
        '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
        # 关节状态 ign -> ROS (标准话题名 /joint_states)
        '/joint_state@sensor_msgs/msg/JointState[ignition.msgs.Model',
        '/model/ranger_mini_v3_upper/pose@geometry_msgs/msg/Pose[ignition.msgs.Pose',
        # Gazebo simulated Ouster data -> ROS 2
        '/ouster/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
        '/ouster/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
    ]
    for j in steering:
        bridge_args.append(
            f'/model/{MODEL_NAME}/joint/{j}/cmd_pos'
            '@std_msgs/msg/Float64]ignition.msgs.Double')
    for j in wheels:
        bridge_args.append(
            f'/model/{MODEL_NAME}/joint/{j}/cmd_vel'
            '@std_msgs/msg/Float64]ignition.msgs.Double')

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=bridge_args,
        output='screen',
        # 关节状态 ROS 侧话题改为标准名 /joint_states（ign 侧仍为 /joint_state）
        remappings=[('/joint_state', '/joint_states')],
    )

    # ---- 3. robot_state_publisher ----
    import xacro
    xacro_file = os.path.join(desc_pkg, 'urdf', 'ranger_mini_v3_upper.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    # ---- 4. 运动控制节点 ----
    motion_control = Node(
        package='ranger_gazebo',
        executable='motion_control_node',
        name='motion_control_node',
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("scene", default_value="loop_corridor"),
        DeclareLaunchArgument("ign_partition", default_value="ranger_mapping_scene"),
        DeclareLaunchArgument("ros_domain_id", default_value="100"),
        DeclareLaunchArgument("ros_localhost_only", default_value="1"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", LaunchConfiguration("ros_localhost_only")),
        SetEnvironmentVariable("IGN_PARTITION", LaunchConfiguration("ign_partition")),
        SetEnvironmentVariable("RANGER_SIM_HEADLESS", LaunchConfiguration("headless")),
        SetEnvironmentVariable("RANGER_SCENE", LaunchConfiguration("scene")),
        gazebo,
        bridge,
        robot_state_pub,
        motion_control,
    ])
