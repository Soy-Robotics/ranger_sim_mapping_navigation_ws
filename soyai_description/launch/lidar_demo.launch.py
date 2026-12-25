"""Standalone ROS 2 Humble / Gazebo Fortress demonstration."""
import atexit
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            SetEnvironmentVariable, Shutdown)
from launch.substitutions import LaunchConfiguration
import xacro
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def prepare_world(share, tmp, description, plugin):
    robot = ET.fromstring(description)
    for mesh in robot.iter('mesh'):
        uri = mesh.attrib['filename']
        if not uri.startswith('package://'):
            continue
        package, name = uri[len('package://'):].split('/', 1)
        file = Path(get_package_share_directory(package)) / name
        mesh.set('filename', file.resolve(strict=True).as_uri())
    source = tmp / 'sensor.urdf'
    ET.ElementTree(robot).write(source, encoding='utf-8', xml_declaration=True)
    sdf = subprocess.check_output(['ign', 'sdf', '-p', str(source)])
    model = ET.fromstring(sdf).find('model')
    if (model is None or [s.get('type') for s in model.iter('sensor')] != ['imu']
            or model.find(f"plugin[@name='{plugin}']") is None):
        raise RuntimeError(f'Gazebo conversion requires {plugin} and one IMU')
    # Older SDFormat releases may omit URDF visual colors.
    colors = {v.find('geometry/mesh').get('filename'): v.find('material/color').get('rgba')
              for v in robot.iter('visual')}
    for visual in model.iter('visual'):
        rgba = colors.get(visual.findtext('geometry/mesh/uri'))
        if not rgba:
            continue
        previous = visual.find('material')
        if previous is not None:
            visual.remove(previous)
        material = ET.SubElement(visual, 'material')
        for key in ('ambient', 'diffuse'):
            ET.SubElement(material, key).text = rgba
    pose = model.find('pose')
    if pose is None:
        pose = ET.SubElement(model, 'pose')
    pose.text = '0 0 0.75 0 0 0'
    scene = ET.parse(share / 'worlds' / 'stand.sdf')
    scene.find('world').append(model)
    output = tmp / 'stand.sdf'
    scene.write(output, encoding='utf-8', xml_declaration=True)
    return output



def launch_nodes(context):
    share = Path(get_package_share_directory('soyai_description'))
    kind = LaunchConfiguration('lidar').perform(context)
    filename, plugin, profile_package = {
        'ouster': ('os1.urdf.xacro', 'soyai::OS1', 'ouster_os1_sim'),
        'ouster_rev8': ('os1_rev8.urdf.xacro', 'soyai::OS1Rev8', 'ouster_os1_sim'),
        'mid360': ('mid360.urdf.xacro', 'soyai::Mid360', None),
        'fairy': ('fairy.urdf.xacro', 'soyai::Fairy', 'robosense_fairy_sim'),
    }[kind]
    description = xacro.process_file(str(share / 'urdf' / filename)).toxml()
    tmp = tempfile.TemporaryDirectory(prefix='soyai_stand_')
    atexit.register(tmp.cleanup)
    world = prepare_world(share, Path(tmp.name), description, plugin)
    actions = []
    bridges = ['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock']
    if profile_package:
        profile = Path(get_package_share_directory(profile_package)) / 'config/fastdds_cloud.xml'
        actions.append(SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', str(profile)))
    else:
        bridges.append('/livox/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU')
    cmd = ['ign', 'gazebo', '-r']
    if LaunchConfiguration('headless').perform(context) == 'true':
        cmd.append('-s')
    return actions + [
        ExecuteProcess(cmd=cmd + [str(world)], output='screen',
                       on_exit=Shutdown(reason='Gazebo closed')),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(description, value_type=str),
                          'use_sim_time': True}]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=bridges),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='ouster', choices=['ouster', 'ouster_rev8', 'mid360', 'fairy']),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=launch_nodes),
    ])
