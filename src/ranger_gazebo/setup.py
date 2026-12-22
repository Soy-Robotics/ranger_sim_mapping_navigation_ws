from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ranger_gazebo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.rviz') + glob('config/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='admin',
    maintainer_email='admin@example.com',
    description='Gazebo simulation control for Ranger Mini V3',
    license='BSD',
    entry_points={
        'console_scripts': [
            'ring_tour = ranger_gazebo.tour:main',
            'demo_camera = ranger_gazebo.camera:main',
            'sim_trace = ranger_gazebo.trace:main',
            'ring_survey = ranger_gazebo.ring_survey:main',
            'demo = ranger_gazebo.demo:main',
            'motion_control_node = ranger_gazebo.motion_control_node:main',
            'teleop_keyboard = ranger_gazebo.teleop:main',
            'sim_pose_odometry = ranger_gazebo.pose_odometry:main',
        ],
    },
)
