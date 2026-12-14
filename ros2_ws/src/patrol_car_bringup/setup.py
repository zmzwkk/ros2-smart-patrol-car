from setuptools import setup
import os
from glob import glob

package_name = 'patrol_car_bringup'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.py'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'web'), glob(os.path.join('web', '*'))),
        (os.path.join('share', package_name, 'urdf'), glob(os.path.join('urdf', '*'))),
        (os.path.join('share', package_name, 'worlds'), glob(os.path.join('worlds', '*.world'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='ROS2 Humble bringup and patrol nodes for STM32+L298N+YDLidar X3 car',
    license='MIT',
    entry_points={
        'console_scripts': [
            'stm32_driver = patrol_car_bringup.stm32_driver_node:main',
            'usb_imu = patrol_car_bringup.usb_imu_node:main',
            'laser_avoidance = patrol_car_bringup.laser_avoidance_node:main',
            'waypoint_patrol = patrol_car_bringup.waypoint_patrol_node:main',
            'web_control = patrol_car_bringup.web_control_node:main',
        ],
    },
)
