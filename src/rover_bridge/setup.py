import os
from glob import glob
from setuptools import setup

package_name = 'rover_bridge'

setup(
    name=package_name,
    version='0.3.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='junyoung',
    maintainer_email='maintainer@example.org',
    description='Rocker-Bogie rover ROS2 serial bridge with 4WS Ackermann and keyboard teleop',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'serial_bridge = rover_bridge.serial_bridge_node:main',
            'teleop_keyboard = rover_bridge.teleop_keyboard_node:main',
        ],
    },
)
