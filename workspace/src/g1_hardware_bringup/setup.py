import os
from glob import glob

from setuptools import setup

package_name = 'g1_hardware_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.json')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*.STL')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ramana',
    description='Bringup for the Unitree G1 23-DoF humanoid',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'g1_cmd_vel_bridge = g1_hardware_bringup.g1_cmd_vel_bridge:main',
            'g1_upper_body_bridge = g1_hardware_bringup.g1_upper_body_bridge:main',
            'g1_joint_state_publisher = g1_hardware_bringup.g1_joint_state_publisher:main',
            'upper_body_demo = g1_hardware_bringup.upper_body_demo:main',
            'livox_to_pointcloud2 = g1_hardware_bringup.livox_to_pointcloud2:main',
            'restamp_node = g1_hardware_bringup.restamp_node:main',
            'g1_odom_publisher=g1_hardware_bringup.g1_odom_publisher:main',
        ],
    },
)
