#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Nav2 多点循环巡检节点 (ROS2 Humble)
- 建图完成并启动 navigation.launch.py 后运行本节点
- 按 WAYPOINTS 列表依次调用 Nav2 NavigateToPose Action 实现自主巡检与动态避障
"""

import json
import math
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose


# 默认预设巡检点列表: (x_米, y_米, yaw_度) —— 当未在网页保存地图航点文件时作为回退
DEFAULT_WAYPOINTS = [
    (1.0, 0.0, 0.0),
    (1.0, 1.0, 90.0),
    (0.0, 1.0, 180.0),
    (0.0, 0.0, 0.0),
]
WAYPOINTS = DEFAULT_WAYPOINTS


def load_waypoints_config(filepath: str, default_loop: bool = True, default_stay: float = 2.0) -> tuple:
    """从 JSON 文件加载航点配置，返回 (waypoints_list, loop, stay_seconds, from_file)。"""
    if filepath and os.path.isfile(filepath):
        try:
            with open(filepath, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if isinstance(data, dict):
                loop = bool(data.get('loop', default_loop))
                try:
                    stay = float(data.get('stay_seconds', default_stay))
                except (TypeError, ValueError):
                    stay = default_stay
                if not math.isfinite(stay):
                    stay = default_stay
                stay = max(0.0, min(60.0, stay))

                raw_list = data.get('waypoints', [])
                parsed = []
                if isinstance(raw_list, list):
                    for item in raw_list:
                        if isinstance(item, dict):
                            x_v, y_v, yaw_v = item.get('x'), item.get('y'), item.get('yaw_deg', 0.0)
                        elif isinstance(item, (list, tuple)) and len(item) >= 3:
                            x_v, y_v, yaw_v = item[0], item[1], item[2]
                        else:
                            continue
                        try:
                            x_f, y_f, yaw_f = float(x_v), float(y_v), float(yaw_v)
                        except (TypeError, ValueError):
                            continue
                        if all(math.isfinite(v) for v in (x_f, y_f, yaw_f)):
                            parsed.append((x_f, y_f, yaw_f))
                return parsed, loop, stay, True
        except Exception:
            pass
    return list(DEFAULT_WAYPOINTS), default_loop, default_stay, False


class WaypointPatrolNode(Node):
    def __init__(self):
        super().__init__('waypoint_patrol_node')
        self.declare_parameter('loop', True)
        self.declare_parameter('stay_seconds', 2.0)  # 每个巡检点停留时间 (秒)
        self.declare_parameter('waypoints_file', '')

        self._default_loop = bool(self.get_parameter('loop').value)
        self._default_stay = float(self.get_parameter('stay_seconds').value)
        raw_wp_file = self.get_parameter('waypoints_file').value or ''
        self.waypoints_file = os.path.expanduser(raw_wp_file)
        self._file_mtime = None
        self._last_empty_warn_time = 0.0

        self.waypoints = list(DEFAULT_WAYPOINTS)
        self.loop = self._default_loop
        self.stay_seconds = self._default_stay
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.idx = 0
        self._reload_waypoints(force=True)

    def _reload_waypoints(self, force: bool = False) -> bool:
        """检测航点 JSON 文件是否更新并热加载。"""
        if not self.waypoints_file or not os.path.isfile(self.waypoints_file):
            if force:
                self.waypoints = list(DEFAULT_WAYPOINTS)
                self.loop = self._default_loop
                self.stay_seconds = self._default_stay
                self.get_logger().info(
                    f'No waypoints file found ({self.waypoints_file or "unset"}), using {len(self.waypoints)} default waypoints.'
                )
            return False

        try:
            mtime = os.path.getmtime(self.waypoints_file)
        except OSError:
            return False

        if not force and mtime == self._file_mtime:
            return False

        wps, loop, stay, from_file = load_waypoints_config(
            self.waypoints_file, self._default_loop, self._default_stay
        )
        if not from_file:
            return False

        self.waypoints = wps
        self.loop = loop
        self.stay_seconds = stay
        self._file_mtime = mtime
        if self.idx >= len(self.waypoints):
            self.idx = 0
        if self.waypoints:
            self.get_logger().info(
                f'Loaded {len(self.waypoints)} waypoints from {self.waypoints_file} (loop={self.loop}, stay={self.stay_seconds}s)'
            )
        else:
            self.get_logger().warn(
                f'Waypoints file {self.waypoints_file} has 0 waypoints; waiting for waypoints to be added on Web UI.'
            )
        return True

    def build_goal(self, x: float, y: float, yaw_deg: float) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        yaw = math.radians(yaw_deg)
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        goal.pose = pose
        return goal

    def run_patrol(self):
        self.get_logger().info('Waiting for Nav2 navigate_to_pose action server...')
        self.client.wait_for_server()
        self.get_logger().info('Nav2 server ready, starting patrol!')

        reject_streak = 0
        while rclpy.ok():
            self._reload_waypoints()
            if not self.waypoints:
                now = time.monotonic()
                if (now - self._last_empty_warn_time) >= 5.0:
                    self._last_empty_warn_time = now
                    self.get_logger().warn('No waypoints configured, waiting...')
                time.sleep(1.0)
                continue

            if self.idx >= len(self.waypoints):
                self.idx = 0
            x, y, yaw = self.waypoints[self.idx]
            self.get_logger().info(f'Going to waypoint [{self.idx + 1}/{len(self.waypoints)}]: x={x}, y={y}, yaw={yaw} deg')

            send_future = self.client.send_goal_async(self.build_goal(x, y, yaw))
            rclpy.spin_until_future_complete(self, send_future)
            goal_handle = send_future.result()

            if not goal_handle or not goal_handle.accepted:
                reject_streak += 1
                if reject_streak <= 10:
                    self.get_logger().warn(f'Goal rejected by Nav2 (attempt {reject_streak}/10), retrying in 2s...')
                    time.sleep(2.0)
                    continue
                self.get_logger().warn('Goal rejected by Nav2 after retries, skipping to next waypoint.')
                reject_streak = 0
            else:
                reject_streak = 0
                result_future = goal_handle.get_result_async()
                rclpy.spin_until_future_complete(self, result_future)
                self.get_logger().info(f'Reached waypoint [{self.idx + 1}], staying {self.stay_seconds}s...')
                time.sleep(self.stay_seconds)

            if self._reload_waypoints():
                continue

            self.idx += 1
            if self.idx >= len(self.waypoints):
                if self.loop:
                    self.idx = 0
                else:
                    self.get_logger().info('Patrol mission completed.')
                    break


def main(args=None):
    rclpy.init(args=args)
    node = WaypointPatrolNode()
    try:
        node.run_patrol()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
