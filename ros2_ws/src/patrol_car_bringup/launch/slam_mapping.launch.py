#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
一键启动 slam_toolbox 在线异步激光建图 (ROS2 Humble)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory('patrol_car_bringup')
    slam_share = get_package_share_directory('slam_toolbox')
    slam_params = os.path.join(pkg_share, 'config', 'slam_toolbox_params.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'slam_params_file': slam_params,
        }.items()
    )

    return LaunchDescription([use_sim_time_arg, slam_launch])
