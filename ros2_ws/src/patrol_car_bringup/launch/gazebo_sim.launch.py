#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Gazebo Classic 仿真启动文件 (ROS2 Humble)
一键启动仿真场景、4WD 巡检小车模型 (/scan, /odom, /imu/data, /cmd_vel) 与可选 Web 控制台
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('patrol_car_bringup')
    gazebo_share = get_package_share_directory('gazebo_ros')

    default_world = os.path.join(pkg_share, 'worlds', 'patrol_arena.world')
    xacro_file = os.path.join(pkg_share, 'urdf', 'patrol_car.urdf.xacro')

    gui_arg = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Whether to launch Gazebo GUI (gzclient)'
    )
    world_arg = DeclareLaunchArgument(
        'world', default_value=default_world,
        description='Full path to Gazebo world file'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    x_pose_arg = DeclareLaunchArgument('x_pose', default_value='0.0')
    y_pose_arg = DeclareLaunchArgument('y_pose', default_value='0.0')
    yaw_pose_arg = DeclareLaunchArgument('yaw_pose', default_value='0.0')
    enable_web_arg = DeclareLaunchArgument(
        'enable_web', default_value='false',
        description='Start Flask Web joystick & mode control server'
    )
    web_port_arg = DeclareLaunchArgument(
        'web_port', default_value='5000',
        description='Flask Web server port'
    )

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gzserver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
        }.items(),
    )

    gzclient_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'gzclient.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }],
    )

    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_patrol_car',
        output='screen',
        arguments=[
            '-topic', '/robot_description',
            '-entity', 'patrol_car',
            '-x', LaunchConfiguration('x_pose'),
            '-y', LaunchConfiguration('y_pose'),
            '-z', '0.05',
            '-Y', LaunchConfiguration('yaw_pose'),
        ],
    )

    web_control_node = Node(
        package='patrol_car_bringup',
        executable='web_control',
        name='web_control_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_web')),
        parameters=[{
            'use_sim_time': use_sim_time,
            'host': '0.0.0.0',
            'port': ParameterValue(LaunchConfiguration('web_port'), value_type=int),
        }],
    )

    return LaunchDescription([
        gui_arg,
        world_arg,
        use_sim_time_arg,
        x_pose_arg,
        y_pose_arg,
        yaw_pose_arg,
        enable_web_arg,
        web_port_arg,
        gzserver_launch,
        gzclient_launch,
        robot_state_publisher_node,
        spawn_entity_node,
        web_control_node,
    ])
