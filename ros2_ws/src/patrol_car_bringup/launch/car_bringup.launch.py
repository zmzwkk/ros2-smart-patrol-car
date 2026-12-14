#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
树莓派 4B 一键启动底盘 + YDLidar X3 + MPU6050 + EKF 融合里程计 (ROS2 Humble)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, LifecycleNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('patrol_car_bringup')
    ydlidar_param = os.path.join(pkg_share, 'config', 'ydlidar_x3.yaml')
    imu_filter_param = os.path.join(pkg_share, 'config', 'imu_filter.yaml')
    ekf_param = os.path.join(pkg_share, 'config', 'ekf.yaml')

    serial_port_arg = DeclareLaunchArgument(
        'serial_port', default_value='/dev/stm32_car',
        description='STM32 serial device path'
    )
    use_rf2o_arg = DeclareLaunchArgument(
        'use_rf2o', default_value='true',
        description='Use rf2o_laser_odometry for planar motion estimation'
    )
    use_imu_arg = DeclareLaunchArgument(
        'use_imu', default_value='true',
        description='Enable IMU and EKF fusion with rf2o'
    )
    imu_source_arg = DeclareLaunchArgument(
        'imu_source', default_value='usb',
        description='IMU source: usb (Type-C USB IMU) or stm32 (onboard MPU6050)'
    )
    imu_port_arg = DeclareLaunchArgument(
        'imu_port', default_value='/dev/imu_usb',
        description='Type-C USB IMU serial device path'
    )
    imu_baudrate_arg = DeclareLaunchArgument(
        'imu_baudrate', default_value='0',
        description='Type-C USB IMU baudrate (0 = auto-probe 115200/9600/921600)'
    )
    imu_mount_flip_arg = DeclareLaunchArgument(
        'imu_mount_flip', default_value='none',
        description='IMU upside-down correction: none, flip_x (y=-y, z=-z), flip_y (x=-x, z=-z)'
    )
    moving_turn_gain_arg = DeclareLaunchArgument(
        'moving_turn_gain', default_value='2.2',
        description='Angular differential gain while moving (1.0 = off, 2.5~3.5 recommended for 4WD skid-steer)'
    )
    inplace_turn_gain_arg = DeclareLaunchArgument(
        'inplace_turn_gain', default_value='1.7',
        description='Angular gain for in-place/low-speed rotation to overcome 4WD skid-steer friction'
    )
    min_inplace_vth_arg = DeclareLaunchArgument(
        'min_inplace_vth', default_value='1.75',
        description='Minimum angular command (rad/s) sent to STM32 during in-place turn'
    )
    max_inplace_vth_arg = DeclareLaunchArgument(
        'max_inplace_vth', default_value='2.2',
        description='Maximum angular command (rad/s) sent to STM32 during in-place turn'
    )
    invert_angular_vel_arg = DeclareLaunchArgument(
        'invert_angular_vel', default_value='true',
        description='Deprecated alias for spin angular inversion'
    )
    invert_spin_angular_vel_arg = DeclareLaunchArgument(
        'invert_spin_angular_vel', default_value='true',
        description='Invert angular command sent to STM32 during in-place spin'
    )
    invert_move_angular_vel_arg = DeclareLaunchArgument(
        'invert_move_angular_vel', default_value='false',
        description='Invert angular command sent to STM32 while moving'
    )
    enable_web_arg = DeclareLaunchArgument(
        'enable_web', default_value='true',
        description='Start Flask Web joystick & mode control server'
    )
    web_port_arg = DeclareLaunchArgument(
        'web_port', default_value='5000',
        description='Flask Web server port'
    )

    use_rf2o = LaunchConfiguration('use_rf2o')
    use_imu = LaunchConfiguration('use_imu')
    imu_source = LaunchConfiguration('imu_source')

    pub_open_loop = ParameterValue(
        PythonExpression(["'", use_rf2o, "'.lower() != 'true'"]),
        value_type=bool
    )
    pub_stm32_imu_param = ParameterValue(
        PythonExpression([
            "'", use_imu, "'.lower() == 'true' and '",
            imu_source, "'.lower() == 'stm32'"
        ]),
        value_type=bool
    )

    cond_ekf = IfCondition(
        PythonExpression(["'", use_rf2o, "'.lower() == 'true' and '", use_imu, "'.lower() == 'true'"])
    )
    cond_rf2o_only = IfCondition(
        PythonExpression(["'", use_rf2o, "'.lower() == 'true' and '", use_imu, "'.lower() != 'true'"])
    )
    cond_imu = IfCondition(
        PythonExpression(["'", use_imu, "'.lower() == 'true'"])
    )
    cond_usb_imu = IfCondition(
        PythonExpression([
            "'", use_imu, "'.lower() == 'true' and '",
            imu_source, "'.lower() == 'usb'"
        ])
    )

    # 1. STM32 串口底盘驱动 (使用 usb IMU 时自动关闭 STM32 侧空 IMU 发布)
    stm32_driver = Node(
        package='patrol_car_bringup',
        executable='stm32_driver',
        name='stm32_driver_node',
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('serial_port'),
            'baudrate': 115200,
            'publish_open_loop_odom': pub_open_loop,
            'publish_imu': pub_stm32_imu_param,
            'imu_mount_flip': LaunchConfiguration('imu_mount_flip'),
            'moving_turn_gain': ParameterValue(LaunchConfiguration('moving_turn_gain'), value_type=float),
            'inplace_turn_gain': ParameterValue(LaunchConfiguration('inplace_turn_gain'), value_type=float),
            'min_inplace_vth': ParameterValue(LaunchConfiguration('min_inplace_vth'), value_type=float),
            'max_inplace_vth': ParameterValue(LaunchConfiguration('max_inplace_vth'), value_type=float),
            'use_imu_turn_pid': ParameterValue(
                PythonExpression(["'", use_imu, "'.lower() == 'true'"]),
                value_type=bool,
            ),
            'invert_angular_vel': ParameterValue(LaunchConfiguration('invert_angular_vel'), value_type=bool),
            'invert_spin_angular_vel': ParameterValue(LaunchConfiguration('invert_spin_angular_vel'), value_type=bool),
            'invert_move_angular_vel': ParameterValue(LaunchConfiguration('invert_move_angular_vel'), value_type=bool),
        }]
    )

    # 1B. Type-C USB 串口 IMU 驱动 (0x7E 0x23 协议)
    usb_imu_node = Node(
        package='patrol_car_bringup',
        executable='usb_imu',
        name='usb_imu_node',
        output='screen',
        condition=cond_usb_imu,
        parameters=[{
            'serial_port': LaunchConfiguration('imu_port'),
            'baudrate': ParameterValue(LaunchConfiguration('imu_baudrate'), value_type=int),
            'imu_frame': 'imu_link',
            'output_rate_hz': 30,
            'calibrate_gyro_samples': 30,
            'imu_mount_flip': LaunchConfiguration('imu_mount_flip'),
        }]
    )

    # 2. YDLidar X3 激光雷达驱动
    ydlidar_node = LifecycleNode(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        namespace='/',
        output='screen',
        emulate_tty=True,
        parameters=[ydlidar_param],
    )

    # 3. 静态 TF: base_footprint -> base_link
    tf_footprint_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_footprint_to_base',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.05',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_footprint', '--child-frame-id', 'base_link']
    )

    # 4. 静态 TF: base_link -> laser
    tf_base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_to_laser',
        arguments=['--x', '0.04', '--y', '0.0', '--z', '0.10',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '3.14159',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser']
    )

    # 5. 静态 TF: base_link -> imu_link (MPU6050 安装位置与姿态，按实际安装调整)
    tf_base_to_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_to_imu',
        arguments=['--x', '0.0', '--y', '0.0', '--z', '0.06',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link']
    )

    # 6A. 激光里程计 (EKF 融合模式: 输出 /odom_rf2o, 不发布 TF, 由 EKF 统一发布 /odom 与 TF)
    rf2o_for_ekf = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        condition=cond_ekf,
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic': '/odom_rf2o',
            'publish_tf': False,
            'base_frame_id': 'base_footprint',
            'odom_frame_id': 'odom',
            'init_pose_from_topic': '',
            'freq': 10.0,
        }]
    )

    # 6B. 激光里程计 (纯激光回退模式: use_imu:=false 时直接输出 /odom 与 TF)
    rf2o_standalone = Node(
        package='rf2o_laser_odometry',
        executable='rf2o_laser_odometry_node',
        name='rf2o_laser_odometry',
        output='screen',
        condition=cond_rf2o_only,
        parameters=[{
            'laser_scan_topic': '/scan',
            'odom_topic': '/odom',
            'publish_tf': True,
            'base_frame_id': 'base_footprint',
            'odom_frame_id': 'odom',
            'init_pose_from_topic': '',
            'freq': 10.0,
        }]
    )

    # 7. Madgwick IMU 姿态滤波 (/imu/data_raw -> /imu/data)
    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter_madgwick',
        output='screen',
        condition=cond_imu,
        parameters=[imu_filter_param],
    )

    # 8. EKF 融合节点 (/odom_rf2o + /imu/data -> /odom 与 odom->base_footprint TF)
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        condition=cond_ekf,
        parameters=[ekf_param],
        remappings=[('odometry/filtered', '/odom')],
    )

    # 9. Flask Web 摇杆遥控与模式切换服务
    web_control_node = Node(
        package='patrol_car_bringup',
        executable='web_control',
        name='web_control_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_web')),
        parameters=[{
            'host': '0.0.0.0',
            'port': ParameterValue(LaunchConfiguration('web_port'), value_type=int),
        }],
    )

    return LaunchDescription([
        serial_port_arg,
        use_rf2o_arg,
        use_imu_arg,
        imu_source_arg,
        imu_port_arg,
        imu_baudrate_arg,
        imu_mount_flip_arg,
        moving_turn_gain_arg,
        inplace_turn_gain_arg,
        min_inplace_vth_arg,
        max_inplace_vth_arg,
        invert_angular_vel_arg,
        invert_spin_angular_vel_arg,
        invert_move_angular_vel_arg,
        enable_web_arg,
        web_port_arg,
        stm32_driver,
        usb_imu_node,
        ydlidar_node,
        tf_footprint_to_base,
        tf_base_to_laser,
        tf_base_to_imu,
        rf2o_for_ekf,
        rf2o_standalone,
        imu_filter_node,
        ekf_node,
        web_control_node,
    ])
