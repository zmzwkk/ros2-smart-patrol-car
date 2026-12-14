#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
纯激光雷达实时避障巡逻节点 (ROS2 Humble, 无需建图)
- 订阅 /scan (YDLidar X3)
- 根据前/左/右三个扇区最近障碍物距离自动决策前进、左转、右转或后退脱困
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class LaserAvoidanceNode(Node):
    def __init__(self):
        super().__init__('laser_avoidance_node')

        self.declare_parameter('safe_distance', 0.45)   # 触发避障距离 (m)
        self.declare_parameter('linear_speed', 0.22)    # 巡航线速度 (m/s)
        self.declare_parameter('angular_speed', 0.90)   # 转向角速度 (rad/s)
        self.declare_parameter('front_half_angle', 30.0)  # 正前方半角 (度)
        self.declare_parameter('side_angle', 75.0)        # 侧方检测边界角 (度)

        self.safe_dist = self.get_parameter('safe_distance').value
        self.linear_speed = self.get_parameter('linear_speed').value
        self.angular_speed = self.get_parameter('angular_speed').value
        self.front_half = self.get_parameter('front_half_angle').value
        self.side_angle = self.get_parameter('side_angle').value

        self.pub_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub_scan = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self._turn_dir = 0
        self.get_logger().info('Laser Avoidance Node started (ROS2 Humble).')

    def scan_callback(self, msg: LaserScan):
        front_min = float('inf')
        left_min = float('inf')
        right_min = float('inf')

        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r) or r <= msg.range_min or r >= msg.range_max:
                continue

            # 角度归一化到 [-180, 180], 0度为雷达正前方
            angle_deg = math.degrees(msg.angle_min + i * msg.angle_increment)
            while angle_deg > 180.0:
                angle_deg -= 360.0
            while angle_deg < -180.0:
                angle_deg += 360.0

            if -self.front_half <= angle_deg <= self.front_half:
                front_min = min(front_min, r)
            elif self.front_half < angle_deg <= self.side_angle:
                left_min = min(left_min, r)
            elif -self.side_angle <= angle_deg < -self.front_half:
                right_min = min(right_min, r)

        cmd = Twist()
        if front_min > self.safe_dist and left_min > self.safe_dist * 0.75 and right_min > self.safe_dist * 0.75:
            # 前方开阔，正常直行并解除转向锁定
            self._turn_dir = 0
            cmd.linear.x = self.linear_speed
            cmd.angular.z = 0.0
        else:
            # 避障转向期间锁定方向，避免正对对称障碍物时左右抖动
            if self._turn_dir == 0:
                self._turn_dir = 1 if left_min >= right_min else -1
            cmd.linear.x = -0.12 if front_min <= self.safe_dist * 0.55 else 0.0
            cmd.angular.z = self._turn_dir * self.angular_speed

        self.pub_vel.publish(cmd)

    def destroy_node(self):
        if rclpy.ok():
            try:
                self.pub_vel.publish(Twist())
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LaserAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
