#!/usr/bin/env python3
"""
Ranger Mini V3 四轮四转向仿真建图启动文件。

启动: Gazebo 场景(含机器人) + 桥接 + robot_state_publisher + 运动控制节点。

用法:
  ros2 launch ranger_gazebo gazebo_sim.launch.py
"""

import os
import fcntl
import subprocess
import tempfile

from launch import LaunchDescription
from launch.actions import Shutdown, DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_prefix
from ranger_gazebo import DEFAULT_SCENE, SCENES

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


    # ---- 1. 启动 Gazebo 场景(含机器人模型) ----
    # 复用 ranger_mapping_test_scene 的 start_scene 脚本(内部已处理 prepare_scene + 渲染路径)
    gazebo = ExecuteProcess(
        cmd=[os.path.join(get_package_prefix('ranger_mapping_test_scene'), 'lib', 'ranger_mapping_test_scene', 'start_scene')],
        sigterm_timeout='16',
        sigkill_timeout='5',
        on_exit=Shutdown(reason='Gazebo exited'),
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
        '/model/ranger_mini_v3_upper/pose@geometry_msgs/msg/PoseStamped[ignition.msgs.Pose',
    ]
    if os.getenv('RANGER_LIDAR', 'ouster') == 'mid360':
        # OS1 publishes both ROS topics itself. Mid-360 bridges only the IMU.
        bridge_args.append('/livox/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU')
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
        remappings=[('/joint_state', '/sim/source_joints'),
                    ('/clock', '/sim/source_clock')],
    )

    # ---- 3. robot_state_publisher ----
    robot_description = subprocess.check_output(
        ['ros2', 'run', 'ranger_mapping_test_scene', 'prepare_scene', '--urdf'],
        text=True)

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
        remappings=[('/cmd_vel', LaunchConfiguration('drive_topic'))],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('drive_topic', default_value='/cmd_vel',
                              choices=['/cmd_vel', '/sim/precision_cmd']),
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("scene", default_value=DEFAULT_SCENE, choices=SCENES),
        DeclareLaunchArgument("ign_partition", default_value="soy_sim_100"),
        DeclareLaunchArgument("ros_domain_id", default_value="100", choices=["100"]),
        DeclareLaunchArgument("ros_localhost_only", default_value="1", choices=["1"]),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", LaunchConfiguration("ros_localhost_only")),
        SetEnvironmentVariable("IGN_PARTITION", LaunchConfiguration("ign_partition")),
        SetEnvironmentVariable("RANGER_SIM_HEADLESS", LaunchConfiguration("headless")),
        SetEnvironmentVariable("RANGER_SCENE", LaunchConfiguration("scene")),
        gazebo,
        bridge,
        Node(package='ranger_sim_support', executable='sim_timing', output='screen'),
        robot_state_pub,
        motion_control,
    ])
