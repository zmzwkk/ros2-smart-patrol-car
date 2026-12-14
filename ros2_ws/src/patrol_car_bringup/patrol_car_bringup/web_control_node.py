#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ROS2 Humble + Flask 轻量级 Web 遥控与模式调度节点
- 提供虚拟摇杆 /api/cmd_vel 与急停 /api/stop
- 支持在 manual / mapping / auto_avoid / patrol 四种模式间互斥切换
- 订阅 /odom, /scan, /map，通过 /api/status 和纯标准库编码的 /api/map.png 实时反馈给浏览器
"""

import json
import logging
import math
import os
import re
import signal
import struct
import subprocess
import threading
import time
import zlib

from ament_index_python.packages import get_package_share_directory
from flask import Flask, Response, jsonify, request, send_file
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

try:
    from robot_localization.srv import SetPose
except ImportError:
    SetPose = None


MAP_NAME_RE = re.compile(r'^[A-Za-z0-9_-]+$')
VALID_MODES = {'manual', 'mapping', 'auto_avoid', 'patrol'}
DEFAULT_WAYPOINTS = [
    {'name': '航点1', 'x': 1.0, 'y': 0.0, 'yaw_deg': 0.0},
    {'name': '航点2', 'x': 1.0, 'y': 1.0, 'yaw_deg': 90.0},
    {'name': '航点3', 'x': 0.0, 'y': 1.0, 'yaw_deg': 180.0},
    {'name': '航点4', 'x': 0.0, 'y': 0.0, 'yaw_deg': 0.0},
]


def parse_map_yaml(yaml_path: str) -> dict | None:
    """使用纯标准库解析 ROS map_saver 生成的 .yaml 文件。"""
    if not yaml_path or not os.path.isfile(yaml_path):
        return None
    try:
        with open(yaml_path, 'r', encoding='utf-8') as f:
            lines = f.readlines()
    except OSError:
        return None

    image_val = None
    resolution = None
    origin_x = 0.0
    origin_y = 0.0
    negate = False

    for raw in lines:
        line = raw.split('#', 1)[0].strip()
        if not line or ':' not in line:
            continue
        key, val = line.split(':', 1)
        key = key.strip()
        val = val.strip()
        if key == 'image':
            image_val = val.strip('\'"')
        elif key == 'resolution':
            try:
                resolution = float(val)
            except ValueError:
                return None
        elif key == 'origin':
            inner = val.strip()
            if inner.startswith('[') and inner.endswith(']'):
                inner = inner[1:-1]
            parts = [p.strip() for p in inner.split(',') if p.strip()]
            if len(parts) >= 2:
                try:
                    origin_x = float(parts[0])
                    origin_y = float(parts[1])
                except ValueError:
                    return None
        elif key == 'negate':
            negate = val.lower() in ('1', 'true', 'yes')

    if not image_val or resolution is None or not math.isfinite(resolution) or resolution <= 0.0:
        return None

    image_path = image_val if os.path.isabs(image_val) else os.path.join(os.path.dirname(yaml_path), image_val)
    return {
        'image_path': os.path.abspath(image_path),
        'resolution': resolution,
        'origin_x': origin_x,
        'origin_y': origin_y,
        'negate': negate,
    }


def read_pgm_file(pgm_path: str, negate: bool = False) -> tuple | None:
    """解析二进制 P5 或 ASCII P2 PGM 灰度图，返回 (width, height, gray_rows)。"""
    try:
        with open(pgm_path, 'rb') as f:
            data = f.read()
    except OSError:
        return None

    n = len(data)
    pos = 0
    tokens = []

    while len(tokens) < 4 and pos < n:
        b = data[pos]
        if b in (9, 10, 13, 32):  # whitespace
            pos += 1
            continue
        if b == 35:  # '#' comment
            nl = data.find(b'\n', pos)
            pos = n if nl < 0 else nl + 1
            continue
        start = pos
        while pos < n and data[pos] not in (9, 10, 13, 32, 35):
            pos += 1
        tokens.append(data[start:pos].decode('ascii', errors='replace'))

    if len(tokens) < 4:
        return None

    magic = tokens[0]
    if magic not in ('P5', 'P2'):
        return None
    try:
        width = int(tokens[1])
        height = int(tokens[2])
        maxval = int(tokens[3])
    except ValueError:
        return None

    if width <= 0 or height <= 0 or maxval <= 0 or maxval > 65535:
        return None

    rows = []
    if magic == 'P5':
        # maxval 后紧跟恰好 1 个空白字节，之后直接是像素字节流
        if pos < n and data[pos] in (9, 10, 13, 32):
            pos += 1
        bpp = 1 if maxval < 256 else 2
        expected = width * height * bpp
        if n - pos < expected:
            return None
        scale = 255.0 / maxval if maxval != 255 else 1.0
        for r in range(height):
            row_bytes = bytearray(width)
            row_off = pos + r * width * bpp
            for c in range(width):
                if bpp == 1:
                    v = data[row_off + c]
                else:
                    v = struct.unpack_from('>H', data, row_off + c * 2)[0]
                if maxval != 255:
                    v = int(round(v * scale))
                v = max(0, min(255, v))
                row_bytes[c] = (255 - v) if negate else v
            rows.append(row_bytes)
        return width, height, rows

    # ASCII P2
    vals = []
    while pos < n and len(vals) < width * height:
        b = data[pos]
        if b in (9, 10, 13, 32):
            pos += 1
            continue
        if b == 35:
            nl = data.find(b'\n', pos)
            pos = n if nl < 0 else nl + 1
            continue
        start = pos
        while pos < n and data[pos] not in (9, 10, 13, 32, 35):
            pos += 1
        try:
            vals.append(int(data[start:pos].decode('ascii')))
        except ValueError:
            return None

    if len(vals) < width * height:
        return None

    scale = 255.0 / maxval if maxval != 255 else 1.0
    for r in range(height):
        row_bytes = bytearray(width)
        base = r * width
        for c in range(width):
            v = vals[base + c]
            if maxval != 255:
                v = int(round(v * scale))
            v = max(0, min(255, v))
            row_bytes[c] = (255 - v) if negate else v
        rows.append(row_bytes)
    return width, height, rows


def read_png_dimensions(png_bytes: bytes) -> tuple | None:
    """从 PNG IHDR 头部读取图像宽高。"""
    if not png_bytes or len(png_bytes) < 24 or png_bytes[:8] != b'\x89PNG\r\n\x1a\n':
        return None
    w, h = struct.unpack('>II', png_bytes[16:24])
    if w <= 0 or h <= 0:
        return None
    return w, h


def sanitize_waypoints_payload(data: dict) -> tuple:
    """校验并规范化网页提交的航点配置。"""
    if not isinstance(data, dict):
        return False, '请求数据格式无效', None

    loop = bool(data.get('loop', True))
    try:
        stay_seconds = float(data.get('stay_seconds', 2.0))
    except (TypeError, ValueError):
        return False, '停留时间必须是有效数字', None
    if not math.isfinite(stay_seconds):
        return False, '停留时间必须是有限数值', None
    stay_seconds = round(max(0.0, min(60.0, stay_seconds)), 1)

    raw_wps = data.get('waypoints', [])
    if not isinstance(raw_wps, list):
        return False, 'waypoints 必须是数组', None
    if len(raw_wps) > 100:
        return False, '航点数量不能超过 100 个', None

    clean_wps = []
    for idx, item in enumerate(raw_wps):
        if not isinstance(item, dict):
            return False, f'第 {idx + 1} 个航点格式无效', None
        try:
            x = float(item.get('x'))
            y = float(item.get('y'))
            yaw_deg = float(item.get('yaw_deg', 0.0))
        except (TypeError, ValueError):
            return False, f'第 {idx + 1} 个航点坐标或角度无效', None
        if not all(math.isfinite(v) for v in (x, y, yaw_deg)):
            return False, f'第 {idx + 1} 个航点包含无效数值', None
        name = str(item.get('name') or f'航点{idx + 1}').strip()[:32] or f'航点{idx + 1}'
        clean_wps.append({
            'name': name,
            'x': round(x, 3),
            'y': round(y, 3),
            'yaw_deg': round(yaw_deg, 1),
        })

    return True, 'OK', {
        'loop': loop,
        'stay_seconds': stay_seconds,
        'waypoints': clean_wps,
    }


def _finite_or_zero(val: float) -> float:
    val_f = float(val)
    return val_f if math.isfinite(val_f) else 0.0


def quat_to_euler_deg(qx: float, qy: float, qz: float, qw: float) -> tuple:
    """将四元数 (x, y, z, w) 转换为 ROS 欧拉角 (roll_deg, pitch_deg, yaw_deg)。"""
    vals = (qx, qy, qz, qw)
    if not all(math.isfinite(v) for v in vals):
        return 0.0, 0.0, 0.0
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm < 1e-6:
        return 0.0, 0.0, 0.0
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm

    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def euler_rad_to_quat(roll: float, pitch: float, yaw: float) -> tuple:
    """将欧拉角 (rad) 转换为归一化四元数 (x, y, z, w)。"""
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


def accel_to_tilt_rad(ax: float, ay: float, az: float) -> tuple:
    """根据三轴加速度估算倾角 (roll_rad, pitch_rad)，作为无四元数原始 IMU 的姿态回退。"""
    if not (math.isfinite(ax) and math.isfinite(ay) and math.isfinite(az)):
        return 0.0, 0.0
    g_mag = math.sqrt(ax * ax + ay * ay + az * az)
    if g_mag < 1e-3:
        return 0.0, 0.0
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.hypot(ay, az))
    return roll, pitch


def encode_grayscale_png(width: int, height: int, gray_rows: list) -> bytes:
    """使用纯 Python 标准库将 8-bit 灰度行列表编码为合法 PNG 字节流。"""
    def make_chunk(chunk_type: bytes, data: bytes) -> bytes:
        chunk = chunk_type + data
        crc = zlib.crc32(chunk) & 0xFFFFFFFF
        return struct.pack('>I', len(data)) + chunk + struct.pack('>I', crc)

    raw = bytearray()
    for row in gray_rows:
        raw.append(0)  # PNG filter type 0 (None)
        raw.extend(row)

    ihdr = struct.pack('>IIBBBBB', width, height, 8, 0, 0, 0, 0)
    idat = zlib.compress(bytes(raw), level=1)
    return (
        b'\x89PNG\r\n\x1a\n'
        + make_chunk(b'IHDR', ihdr)
        + make_chunk(b'IDAT', idat)
        + make_chunk(b'IEND', b'')
    )


class WebControlNode(Node):
    def __init__(self):
        super().__init__('web_control_node')

        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 5000)
        self.declare_parameter('maps_dir', os.path.expanduser('~/maps'))
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('max_linear_vel', 0.40)
        self.declare_parameter('max_angular_vel', 1.80)
        self.declare_parameter('mapping_max_linear_vel', 0.32)
        self.declare_parameter('mapping_max_angular_vel', 0.75)

        self.host = self.get_parameter('host').value
        self.port = int(self.get_parameter('port').value)
        self.maps_dir = os.path.expanduser(self.get_parameter('maps_dir').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.max_vx = float(self.get_parameter('max_linear_vel').value)
        self.max_wz = float(self.get_parameter('max_angular_vel').value)
        self.mapping_max_vx = float(self.get_parameter('mapping_max_linear_vel').value)
        self.mapping_max_wz = float(self.get_parameter('mapping_max_angular_vel').value)

        os.makedirs(self.maps_dir, exist_ok=True)

        # 模式与子进程管理状态
        self._mode_lock = threading.Lock()
        self._proc_lock = threading.Lock()
        self.mode = 'manual'
        self.active_map = ''
        self.managed_procs = []
        self.last_message = '系统就绪 (手动遥控模式)'

        # 摇杆命令状态
        self._joy_lock = threading.Lock()
        self._pub_vel_lock = threading.Lock()
        self.joy_vx = 0.0
        self.joy_wz = 0.0
        self.last_joy_time = 0.0
        self._joy_active = False

        # 传感器实时缓存
        self._state_lock = threading.Lock()
        self.odom_state = {'x': 0.0, 'y': 0.0, 'yaw_deg': 0.0, 'vx': 0.0, 'wz': 0.0}
        self.front_min_m = None
        self.scan_points = []
        self.latest_map_msg = None
        self._last_odom_cb_time = 0.0
        self._last_scan_cb_time = 0.0
        self._last_imu_cb_time = 0.0
        self._last_imu_data_time = 0.0
        self._last_imu_any_time = 0.0
        self._raw_imu_last_time = 0.0
        self._raw_imu_yaw_rad = 0.0
        self._map_png_cache_key = None
        self._map_png_cache_bytes = None
        self._maps_list_cache = []
        self._maps_list_cache_time = 0.0
        self.imu_state = {
            'online': False,
            'source': '',
            'frame_id': '',
            'has_orientation': False,
            'roll_deg': 0.0,
            'pitch_deg': 0.0,
            'yaw_deg': 0.0,
            'quat': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0},
            'gyro': {'x': 0.0, 'y': 0.0, 'z': 0.0},
            'accel': {'x': 0.0, 'y': 0.0, 'z': 0.0},
            'age_ms': None,
        }

        # ROS2 发布者
        self.pub_vel = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_init_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.pub_set_pose = self.create_publisher(PoseWithCovarianceStamped, '/set_pose', 10)
        self.cli_set_pose = self.create_client(SetPose, '/set_pose') if SetPose is not None else None

        # ROS2 订阅者
        self.sub_odom = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.sub_scan = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.sub_imu = self.create_subscription(
            Imu, '/imu/data', self.imu_data_callback, qos_profile_sensor_data
        )
        self.sub_imu_raw = self.create_subscription(
            Imu, '/imu/data_raw', self.imu_raw_callback, qos_profile_sensor_data
        )
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.sub_map = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)

        # 10Hz 摇杆保活与超时停机定时器
        self.joy_timer = self.create_timer(0.1, self.joy_keepalive_loop)

        self.web_index_path = self._resolve_web_index()
        self.get_logger().info(f'Web control node ready on http://{self.host}:{self.port} (maps_dir={self.maps_dir})')

    def _resolve_web_index(self) -> str:
        try:
            share_dir = get_package_share_directory('patrol_car_bringup')
            candidate = os.path.join(share_dir, 'web', 'index.html')
            if os.path.isfile(candidate):
                return candidate
        except Exception:
            pass
        return os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'web', 'index.html'))

    # ---------------- ROS2 Callbacks ----------------
    def odom_callback(self, msg: Odometry):
        now = time.monotonic()
        if (now - self._last_odom_cb_time) < 0.10:
            return
        self._last_odom_cb_time = now
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw_deg = math.degrees(math.atan2(siny_cosp, cosy_cosp))
        with self._state_lock:
            self.odom_state = {
                'x': round(msg.pose.pose.position.x, 3),
                'y': round(msg.pose.pose.position.y, 3),
                'yaw_deg': round(yaw_deg, 1),
                'vx': round(msg.twist.twist.linear.x, 3),
                'wz': round(msg.twist.twist.angular.z, 3),
            }

    def scan_callback(self, msg: LaserScan):
        now = time.monotonic()
        if (now - self._last_scan_cb_time) < 0.25:
            return
        self._last_scan_cb_time = now
        n = len(msg.ranges)
        if n == 0:
            return
        step = max(1, n // 90)
        pts = []
        front_min = float('inf')

        for i in range(n):
            r = msg.ranges[i]
            if math.isnan(r) or math.isinf(r) or r <= msg.range_min or r >= msg.range_max:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            # 归一化到 [-pi, pi]
            while angle > math.pi:
                angle -= 2.0 * math.pi
            while angle < -math.pi:
                angle += 2.0 * math.pi

            if -0.5236 <= angle <= 0.5236:  # 前方 +-30 度
                if r < front_min:
                    front_min = r

            if i % step == 0:
                pts.append([round(angle, 3), round(r, 3)])

        with self._state_lock:
            self.front_min_m = None if math.isinf(front_min) else round(front_min, 3)
            self.scan_points = pts

    def map_callback(self, msg: OccupancyGrid):
        with self._state_lock:
            self.latest_map_msg = msg
            self._map_png_cache_key = None
            self._map_png_cache_bytes = None

    def imu_data_callback(self, msg: Imu):
        now = time.monotonic()
        if (now - self._last_imu_cb_time) < 0.10:
            return
        self._last_imu_cb_time = now
        with self._state_lock:
            self._last_imu_data_time = now
        self._update_imu_state(msg, '/imu/data', now)

    def imu_raw_callback(self, msg: Imu):
        now = time.monotonic()
        with self._state_lock:
            has_recent_filtered = (
                self._last_imu_data_time > 0.0 and (now - self._last_imu_data_time) < 1.5
            )
        if has_recent_filtered:
            return
        if (now - self._last_imu_cb_time) < 0.10:
            return
        self._last_imu_cb_time = now
        self._update_imu_state(msg, '/imu/data_raw', now)

    def _update_imu_state(self, msg: Imu, source: str, now: float):
        gx = _finite_or_zero(msg.angular_velocity.x)
        gy = _finite_or_zero(msg.angular_velocity.y)
        gz = _finite_or_zero(msg.angular_velocity.z)
        ax = _finite_or_zero(msg.linear_acceleration.x)
        ay = _finite_or_zero(msg.linear_acceleration.y)
        az = _finite_or_zero(msg.linear_acceleration.z)

        qx = float(msg.orientation.x)
        qy = float(msg.orientation.y)
        qz = float(msg.orientation.z)
        qw = float(msg.orientation.w)
        q_cov0 = float(msg.orientation_covariance[0]) if len(msg.orientation_covariance) > 0 else 0.0
        q_norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) if all(
            math.isfinite(v) for v in (qx, qy, qz, qw)
        ) else 0.0
        has_orientation = (q_cov0 >= 0.0) and (q_norm > 1e-6)

        with self._state_lock:
            if has_orientation:
                qx, qy, qz, qw = qx / q_norm, qy / q_norm, qz / q_norm, qw / q_norm
                roll_deg, pitch_deg, yaw_deg = quat_to_euler_deg(qx, qy, qz, qw)
                self._raw_imu_yaw_rad = math.radians(yaw_deg)
                self._raw_imu_last_time = now
            else:
                roll_rad, pitch_rad = accel_to_tilt_rad(ax, ay, az)
                if self._raw_imu_last_time > 0.0:
                    dt = now - self._raw_imu_last_time
                    if 0.0 < dt < 0.5:
                        self._raw_imu_yaw_rad = (self._raw_imu_yaw_rad + gz * dt + math.pi) % (2.0 * math.pi) - math.pi
                self._raw_imu_last_time = now
                qx, qy, qz, qw = euler_rad_to_quat(roll_rad, pitch_rad, self._raw_imu_yaw_rad)
                roll_deg = math.degrees(roll_rad)
                pitch_deg = math.degrees(pitch_rad)
                yaw_deg = math.degrees(self._raw_imu_yaw_rad)

            self._last_imu_any_time = now
            self.imu_state = {
                'online': True,
                'source': source,
                'frame_id': msg.header.frame_id or '',
                'has_orientation': has_orientation,
                'roll_deg': round(roll_deg, 1),
                'pitch_deg': round(pitch_deg, 1),
                'yaw_deg': round(yaw_deg, 1),
                'quat': {
                    'x': round(qx, 4),
                    'y': round(qy, 4),
                    'z': round(qz, 4),
                    'w': round(qw, 4),
                },
                'gyro': {
                    'x': round(gx, 3),
                    'y': round(gy, 3),
                    'z': round(gz, 3),
                },
                'accel': {
                    'x': round(ax, 2),
                    'y': round(ay, 2),
                    'z': round(az, 2),
                },
                'age_ms': 0,
            }

    def get_imu_dict(self) -> dict:
        now = time.monotonic()
        with self._state_lock:
            imu = dict(self.imu_state)
            imu['quat'] = dict(self.imu_state['quat'])
            imu['gyro'] = dict(self.imu_state['gyro'])
            imu['accel'] = dict(self.imu_state['accel'])
            last_t = self._last_imu_any_time

        if last_t > 0.0:
            age = max(0.0, now - last_t)
            imu['age_ms'] = int(age * 1000)
            imu['online'] = age < 1.5
        else:
            imu['age_ms'] = None
            imu['online'] = False
        return imu

    def joy_keepalive_loop(self):
        with self._mode_lock:
            allow_joy = self.mode in ('manual', 'mapping')
        if not allow_joy:
            return

        now = time.monotonic()
        with self._joy_lock:
            if not self._joy_active:
                return
            if (now - self.last_joy_time) > self.cmd_timeout:
                self.joy_vx = 0.0
                self.joy_wz = 0.0
                self._joy_active = False
                self._publish_zero_vel(repeat=1)
                return
            vx = self.joy_vx
            wz = self.joy_wz

        self._publish_vel(vx, wz)

    def _publish_vel(self, vx: float, wz: float):
        if not rclpy.ok():
            return
        twist = Twist()
        twist.linear.x = vx
        twist.angular.z = wz
        try:
            with self._pub_vel_lock:
                self.pub_vel.publish(twist)
        except Exception:
            pass

    def _publish_zero_vel(self, repeat: int = 3):
        if not rclpy.ok():
            return
        zero = Twist()
        try:
            with self._pub_vel_lock:
                for _ in range(repeat):
                    self.pub_vel.publish(zero)
        except Exception:
            pass

    def reset_odom_pose(self, timeout_sec: float = 1.5) -> bool:
        """在开启建图前重置 EKF 里程计位姿为 (0, 0, 0°)。"""
        if not rclpy.ok():
            return False

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = 'odom'
        pose_msg.pose.pose.position.x = 0.0
        pose_msg.pose.pose.position.y = 0.0
        pose_msg.pose.pose.position.z = 0.0
        pose_msg.pose.pose.orientation.w = 1.0
        for idx in (0, 7, 14, 21, 28, 35):
            pose_msg.pose.covariance[idx] = 1e-6

        if self.cli_set_pose is not None and self.cli_set_pose.wait_for_service(timeout_sec=0.5):
            try:
                req = SetPose.Request()
                req.pose = pose_msg
                future = self.cli_set_pose.call_async(req)
                done_evt = threading.Event()
                future.add_done_callback(lambda _f: done_evt.set())
                if done_evt.wait(timeout=timeout_sec) and future.exception() is None:
                    time.sleep(0.25)
                    self.get_logger().info('已通过 /set_pose 重置 EKF 里程计为 (0, 0, 0°)')
                    return True
            except Exception as e:
                self.get_logger().warn(f'调用 /set_pose 服务重置里程计失败: {e}')

        if self.pub_set_pose.get_subscription_count() > 0:
            try:
                self.pub_set_pose.publish(pose_msg)
                time.sleep(0.25)
                self.get_logger().info('已通过 /set_pose 话题重置 EKF 里程计为 (0, 0, 0°)')
                return True
            except Exception as e:
                self.get_logger().warn(f'发布 /set_pose 重置里程计失败: {e}')

        self.get_logger().info('未检测到 /set_pose 订阅或服务，跳过里程计原点重置')
        return False

    # ---------------- Process Management ----------------
    def _terminate_proc_group(self, proc: subprocess.Popen):
        if proc.poll() is not None:
            return
        use_pg = hasattr(os, 'killpg') and hasattr(os, 'getpgid')
        try:
            if use_pg:
                pgid = os.getpgid(proc.pid)
                os.killpg(pgid, signal.SIGINT)
            else:
                proc.terminate()
            proc.wait(timeout=3.0)
            return
        except subprocess.TimeoutExpired:
            pass
        except ProcessLookupError:
            return

        try:
            if use_pg:
                pgid = os.getpgid(proc.pid)
                os.killpg(pgid, signal.SIGTERM)
            else:
                proc.terminate()
            proc.wait(timeout=2.0)
            return
        except subprocess.TimeoutExpired:
            pass
        except ProcessLookupError:
            return

        try:
            if use_pg:
                pgid = os.getpgid(proc.pid)
                os.killpg(pgid, signal.SIGKILL)
            else:
                proc.kill()
            proc.wait(timeout=1.0)
        except Exception:
            pass

    def _stop_managed_procs(self):
        with self._mode_lock:
            procs = list(self.managed_procs)
            self.managed_procs.clear()
        for proc in reversed(procs):
            self._terminate_proc_group(proc)
        with self._joy_lock:
            self.joy_vx = 0.0
            self.joy_wz = 0.0
            self._joy_active = False
        self._publish_zero_vel(repeat=3)

    def _spawn_proc(self, cmd: list) -> subprocess.Popen:
        kwargs = {'start_new_session': True} if os.name == 'posix' else {}
        proc = subprocess.Popen(cmd, **kwargs)
        with self._mode_lock:
            self.managed_procs.append(proc)
        return proc

    def list_maps(self) -> list:
        now = time.monotonic()
        with self._state_lock:
            if (now - self._maps_list_cache_time) < 2.0 and self._maps_list_cache:
                return list(self._maps_list_cache)
        if not os.path.isdir(self.maps_dir):
            return []
        files = [f for f in os.listdir(self.maps_dir) if f.endswith('.yaml')]
        files.sort()
        with self._state_lock:
            self._maps_list_cache = list(files)
            self._maps_list_cache_time = now
        return files

    # ---------------- Web Actions ----------------
    def set_joystick_vel(self, vx: float, wz: float, mapping_slow: bool = True) -> tuple:
        with self._mode_lock:
            mode = self.mode
            if mode not in ('manual', 'mapping'):
                return False, f'当前模式 ({mode}) 锁定摇杆，请先急停或切回手动模式'
        if mode == 'mapping' and mapping_slow:
            vx_limit = min(self.max_vx, self.mapping_max_vx)
            wz_limit = min(self.max_wz, self.mapping_max_wz)
        else:
            vx_limit = self.max_vx
            wz_limit = self.max_wz
        vx_clamped = max(-vx_limit, min(vx_limit, float(vx)))
        wz_clamped = max(-wz_limit, min(wz_limit, float(wz)))
        with self._joy_lock:
            self.joy_vx = vx_clamped
            self.joy_wz = wz_clamped
            self.last_joy_time = time.monotonic()
            self._joy_active = (abs(vx_clamped) > 1e-4 or abs(wz_clamped) > 1e-4)

        self._publish_vel(vx_clamped, wz_clamped)
        return True, 'OK'

    def emergency_stop(self) -> str:
        with self._proc_lock:
            with self._mode_lock:
                self.mode = 'manual'
                self.last_message = '正在执行急停...'
            self._stop_managed_procs()
            with self._mode_lock:
                self.mode = 'manual'
                self.last_message = '已执行急停，切回手动遥控模式'
                msg = self.last_message
            self.get_logger().warn(msg)
            return msg

    def switch_mode(self, target_mode: str, map_name: str = '') -> tuple:
        if target_mode not in VALID_MODES:
            return False, f'不支持的模式: {target_mode}'

        with self._proc_lock:
            if target_mode == 'patrol':
                raw_name = (map_name or '').strip()
                stem = raw_name[:-5] if raw_name.endswith('.yaml') else raw_name
                if not stem or not MAP_NAME_RE.match(stem):
                    return False, '请选择有效的地图文件'
                map_path = os.path.join(self.maps_dir, f'{stem}.yaml')
                if not os.path.isfile(map_path):
                    return False, f'地图文件不存在: {stem}.yaml'

            self._stop_managed_procs()
            with self._state_lock:
                if target_mode in ('manual', 'auto_avoid', 'mapping'):
                    self.latest_map_msg = None

            use_sim = bool(self.get_parameter('use_sim_time').value)
            sim_launch_arg = ['use_sim_time:=true'] if use_sim else []
            sim_run_args = ['--ros-args', '-p', 'use_sim_time:=true'] if use_sim else []

            try:
                if target_mode == 'manual':
                    new_mode = 'manual'
                    new_active_map = None
                    new_msg = '已切换到手动遥控模式'
                elif target_mode == 'mapping':
                    odom_reset = self.reset_odom_pose()
                    self._spawn_proc(['ros2', 'launch', 'patrol_car_bringup', 'slam_mapping.launch.py', *sim_launch_arg])
                    new_mode = 'mapping'
                    new_active_map = None
                    new_msg = (
                        '已重置里程计原点并启动激光建图 (SLAM Toolbox)，请使用摇杆慢速控车'
                        if odom_reset
                        else '已启动激光建图 (SLAM Toolbox)，请使用摇杆慢速控车'
                    )
                elif target_mode == 'auto_avoid':
                    self._spawn_proc(['ros2', 'run', 'patrol_car_bringup', 'laser_avoidance', *sim_run_args])
                    new_mode = 'auto_avoid'
                    new_active_map = None
                    new_msg = '已启动无图激光避障巡逻'
                elif target_mode == 'patrol':
                    stem = map_name[:-5] if map_name.endswith('.yaml') else map_name
                    map_path = os.path.join(self.maps_dir, f'{stem}.yaml')
                    wp_path = self._waypoints_path(stem)
                    self._spawn_proc([
                        'ros2', 'launch', 'patrol_car_bringup', 'navigation.launch.py',
                        f'map:={map_path}', *sim_launch_arg
                    ])
                    patrol_cmd = [
                        'ros2', 'run', 'patrol_car_bringup', 'waypoint_patrol',
                        '--ros-args', '-p', f'waypoints_file:={wp_path}'
                    ]
                    if use_sim:
                        patrol_cmd.extend(['-p', 'use_sim_time:=true'])
                    self._spawn_proc(patrol_cmd)
                    new_mode = 'patrol'
                    new_active_map = f'{stem}.yaml'
                    new_msg = f'已启动有图自动巡航 (地图: {stem}.yaml)'

                with self._mode_lock:
                    self.mode = new_mode
                    if new_active_map is not None:
                        self.active_map = new_active_map
                    self.last_message = new_msg
                self.get_logger().info(new_msg)
                return True, new_msg
            except Exception as e:
                self._stop_managed_procs()
                err_msg = f'启动模式 {target_mode} 失败: {e}'
                with self._mode_lock:
                    self.mode = 'manual'
                    self.last_message = err_msg
                self.get_logger().error(err_msg)
                return False, err_msg

    def save_map(self, map_name: str) -> tuple:
        stem = (map_name or '').strip()
        if stem.endswith('.yaml'):
            stem = stem[:-5]
        if not stem or not MAP_NAME_RE.match(stem):
            return False, '地图名称只能包含字母、数字、下划线或短横线'

        os.makedirs(self.maps_dir, exist_ok=True)
        out_prefix = os.path.join(self.maps_dir, stem)
        use_sim = bool(self.get_parameter('use_sim_time').value)
        sim_run_args = ['--ros-args', '-p', 'use_sim_time:=true'] if use_sim else []
        try:
            res = subprocess.run(
                ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', out_prefix, *sim_run_args],
                capture_output=True,
                text=True,
                timeout=15.0,
            )
            if res.returncode == 0 and os.path.isfile(f'{out_prefix}.yaml'):
                with self._state_lock:
                    self._maps_list_cache_time = 0.0
                with self._mode_lock:
                    self.active_map = f'{stem}.yaml'
                    self.last_message = f'地图已保存为 {stem}.yaml'
                return True, self.last_message
            err = (res.stderr or res.stdout or '未知错误').strip().splitlines()[-1:]
            return False, f'保存地图失败: {" ".join(err)}'
        except subprocess.TimeoutExpired:
            return False, '保存地图超时，请确认当前已开启建图节点并有 /map 数据'
        except Exception as e:
            return False, f'保存地图异常: {e}'

    def set_initial_pose(self, x: float = 0.0, y: float = 0.0, yaw_deg: float = 0.0) -> str:
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        yaw = math.radians(float(yaw_deg))
        msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(yaw * 0.5)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.07
        self.pub_init_pose.publish(msg)
        with self._mode_lock:
            self.last_message = f'已发布初始位姿 ({x:.2f}, {y:.2f}, {yaw_deg:.0f}°)'
            return self.last_message

    def _resolve_map_stem(self, map_name: str) -> str | None:
        raw_name = (map_name or '').strip()
        stem = raw_name[:-5] if raw_name.endswith('.yaml') else raw_name
        if not stem or not MAP_NAME_RE.match(stem):
            return None
        return stem

    def _waypoints_path(self, stem: str) -> str:
        return os.path.join(self.maps_dir, f'{stem}.waypoints.json')

    def _load_saved_map_info(self, map_name: str) -> dict | None:
        stem = self._resolve_map_stem(map_name)
        if not stem:
            return None
        yaml_path = os.path.join(self.maps_dir, f'{stem}.yaml')
        parsed = parse_map_yaml(yaml_path)
        if not parsed:
            return None
        try:
            maps_root = os.path.abspath(self.maps_dir)
            img_abs = os.path.abspath(parsed['image_path'])
            if os.path.commonpath([maps_root, img_abs]) != maps_root:
                return None
        except ValueError:
            return None
        if not os.path.isfile(parsed['image_path']):
            return None
        parsed['stem'] = stem
        return parsed

    def get_waypoints(self, map_name: str) -> tuple:
        stem = self._resolve_map_stem(map_name)
        if not stem:
            return False, {'ok': False, 'message': '请先选择有效的地图文件'}
        map_yaml = os.path.join(self.maps_dir, f'{stem}.yaml')
        if not os.path.isfile(map_yaml):
            return False, {'ok': False, 'message': f'地图文件不存在: {stem}.yaml'}

        wp_path = self._waypoints_path(stem)
        if os.path.isfile(wp_path):
            try:
                with open(wp_path, 'r', encoding='utf-8') as f:
                    raw = json.load(f)
                ok, _msg, clean = sanitize_waypoints_payload(raw)
                if ok and clean is not None:
                    return True, {
                        'ok': True,
                        'map_name': f'{stem}.yaml',
                        'is_default': False,
                        **clean,
                    }
            except Exception:
                pass

        return True, {
            'ok': True,
            'map_name': f'{stem}.yaml',
            'is_default': True,
            'loop': True,
            'stay_seconds': 2.0,
            'waypoints': [dict(w) for w in DEFAULT_WAYPOINTS],
        }

    def save_waypoints(self, map_name: str, payload: dict) -> tuple:
        stem = self._resolve_map_stem(map_name)
        if not stem:
            return False, '请先选择有效的地图文件', None
        map_yaml = os.path.join(self.maps_dir, f'{stem}.yaml')
        if not os.path.isfile(map_yaml):
            return False, f'地图文件不存在: {stem}.yaml', None

        ok, msg, clean = sanitize_waypoints_payload(payload)
        if not ok or clean is None:
            return False, msg, None

        os.makedirs(self.maps_dir, exist_ok=True)
        wp_path = self._waypoints_path(stem)
        tmp_path = f'{wp_path}.tmp'
        try:
            with open(tmp_path, 'w', encoding='utf-8') as f:
                json.dump(clean, f, ensure_ascii=False, indent=2)
            os.replace(tmp_path, wp_path)
        except OSError as e:
            return False, f'保存航点文件失败: {e}', None

        with self._mode_lock:
            self.last_message = f'已保存 {len(clean["waypoints"])} 个巡航航点 ({stem}.yaml)'
            saved_msg = self.last_message
        return True, saved_msg, clean

    def get_map_meta(self, map_name: str = '') -> dict:
        with self._mode_lock:
            mode = self.mode
        with self._state_lock:
            msg = self.latest_map_msg

        if msg is not None and msg.info.width > 0 and msg.info.height > 0 and (
            mode in ('mapping', 'patrol') or not map_name
        ):
            return {
                'ok': True,
                'source': 'live',
                'width': int(msg.info.width),
                'height': int(msg.info.height),
                'resolution': round(float(msg.info.resolution), 6),
                'origin_x': round(float(msg.info.origin.position.x), 4),
                'origin_y': round(float(msg.info.origin.position.y), 4),
            }

        info = self._load_saved_map_info(map_name)
        if not info:
            return {'ok': False}

        img_path = info['image_path']
        ext = os.path.splitext(img_path)[1].lower()
        dims = None
        if ext == '.png':
            try:
                with open(img_path, 'rb') as f:
                    dims = read_png_dimensions(f.read(32))
            except OSError:
                dims = None
        elif ext == '.pgm':
            pgm = read_pgm_file(img_path, negate=info['negate'])
            if pgm is not None:
                dims = (pgm[0], pgm[1])

        if dims is None:
            return {'ok': False}
        return {
            'ok': True,
            'source': 'file',
            'map_name': f"{info['stem']}.yaml",
            'width': int(dims[0]),
            'height': int(dims[1]),
            'resolution': round(float(info['resolution']), 6),
            'origin_x': round(float(info['origin_x']), 4),
            'origin_y': round(float(info['origin_y']), 4),
        }

    def render_map_png(self, map_name: str = '') -> bytes | None:
        with self._mode_lock:
            mode = self.mode
        with self._state_lock:
            msg = self.latest_map_msg

        if msg is not None and msg.info.width > 0 and msg.info.height > 0 and (
            mode in ('mapping', 'patrol') or not map_name
        ):
            key = (
                'live',
                id(msg),
                msg.header.stamp.sec,
                msg.header.stamp.nanosec,
                msg.info.width,
                msg.info.height,
            )
            with self._state_lock:
                if self._map_png_cache_key == key and self._map_png_cache_bytes is not None:
                    return self._map_png_cache_bytes

            w = msg.info.width
            h = msg.info.height
            data = msg.data
            lut = {
                -1: 128,
                0: 245,
            }
            rows = []
            # 栅格地图原点在左下角，PNG 行序从上到下，因此翻转行序
            for r in range(h - 1, -1, -1):
                start = r * w
                row_bytes = bytearray(w)
                for c in range(w):
                    val = data[start + c]
                    if val in lut:
                        row_bytes[c] = lut[val]
                    elif val >= 50:
                        row_bytes[c] = 20
                    else:
                        row_bytes[c] = max(20, min(245, 245 - int(val * 2.25)))
                rows.append(row_bytes)
            png_bytes = encode_grayscale_png(w, h, rows)
            with self._state_lock:
                self._map_png_cache_key = key
                self._map_png_cache_bytes = png_bytes
            return png_bytes

        info = self._load_saved_map_info(map_name)
        if not info:
            return None
        img_path = info['image_path']
        ext = os.path.splitext(img_path)[1].lower()
        if ext == '.png':
            try:
                with open(img_path, 'rb') as f:
                    return f.read()
            except OSError:
                return None
        if ext == '.pgm':
            try:
                st = os.stat(img_path)
            except OSError:
                return None
            key = ('file', img_path, st.st_mtime_ns, st.st_size, info['negate'])
            with self._state_lock:
                if self._map_png_cache_key == key and self._map_png_cache_bytes is not None:
                    return self._map_png_cache_bytes
            pgm = read_pgm_file(img_path, negate=info['negate'])
            if pgm is None:
                return None
            png_bytes = encode_grayscale_png(pgm[0], pgm[1], pgm[2])
            with self._state_lock:
                self._map_png_cache_key = key
                self._map_png_cache_bytes = png_bytes
            return png_bytes
        return None

    def get_status_dict(self) -> dict:
        with self._mode_lock:
            mode = self.mode
            active_map = self.active_map
            last_message = self.last_message
            procs_alive = sum(1 for p in self.managed_procs if p.poll() is None)

        with self._state_lock:
            odom = dict(self.odom_state)
            front_min = self.front_min_m
            scan_points = list(self.scan_points)
            has_map_img = self.latest_map_msg is not None

        imu = self.get_imu_dict()
        return {
            'mode': mode,
            'procs_alive': procs_alive,
            'odom': odom,
            'imu': imu,
            'front_min_m': front_min,
            'scan_points': scan_points,
            'maps': self.list_maps(),
            'active_map': active_map,
            'has_map_img': has_map_img,
            'last_message': last_message,
        }

    def destroy_node(self):
        with self._proc_lock:
            self._stop_managed_procs()
        super().destroy_node()


def create_flask_app(ros_node: WebControlNode) -> Flask:
    app = Flask(__name__)
    logging.getLogger('werkzeug').setLevel(logging.ERROR)

    @app.route('/')
    def index():
        resp = send_file(ros_node.web_index_path)
        resp.headers['Cache-Control'] = 'no-store, no-cache, must-revalidate'
        return resp

    @app.route('/api/status', methods=['GET'])
    def api_status():
        return jsonify(ros_node.get_status_dict())

    @app.route('/api/imu', methods=['GET'])
    def api_imu():
        return jsonify(ros_node.get_imu_dict())

    @app.route('/api/cmd_vel', methods=['POST'])
    def api_cmd_vel():
        data = request.get_json(silent=True) or {}
        vx = data.get('linear_x', 0.0)
        wz = data.get('angular_z', 0.0)
        mapping_slow = bool(data.get('mapping_slow', True))
        ok, msg = ros_node.set_joystick_vel(vx, wz, mapping_slow=mapping_slow)
        if not ok:
            return jsonify({'ok': False, 'message': msg}), 409
        return jsonify({'ok': True, 'message': msg})

    @app.route('/api/stop', methods=['POST'])
    def api_stop():
        msg = ros_node.emergency_stop()
        return jsonify({'ok': True, 'message': msg})

    @app.route('/api/mode', methods=['POST'])
    def api_mode():
        data = request.get_json(silent=True) or {}
        mode = data.get('mode', '')
        map_name = data.get('map_name', '')
        ok, msg = ros_node.switch_mode(mode, map_name)
        return jsonify({'ok': ok, 'message': msg}), (200 if ok else 400)

    @app.route('/api/save_map', methods=['POST'])
    def api_save_map():
        data = request.get_json(silent=True) or {}
        map_name = data.get('map_name', '')
        ok, msg = ros_node.save_map(map_name)
        return jsonify({'ok': ok, 'message': msg}), (200 if ok else 400)

    @app.route('/api/set_initial_pose', methods=['POST'])
    def api_set_initial_pose():
        data = request.get_json(silent=True) or {}
        msg = ros_node.set_initial_pose(
            x=data.get('x', 0.0),
            y=data.get('y', 0.0),
            yaw_deg=data.get('yaw_deg', 0.0),
        )
        return jsonify({'ok': True, 'message': msg})

    @app.route('/api/map.png', methods=['GET'])
    def api_map_png():
        map_name = request.args.get('map_name', '')
        png_bytes = ros_node.render_map_png(map_name=map_name)
        if png_bytes is None:
            return Response(status=204)
        return Response(png_bytes, mimetype='image/png', headers={'Cache-Control': 'no-store'})

    @app.route('/api/map_meta', methods=['GET'])
    def api_map_meta():
        map_name = request.args.get('map_name', '')
        return jsonify(ros_node.get_map_meta(map_name=map_name))

    @app.route('/api/waypoints', methods=['GET', 'POST'])
    def api_waypoints():
        if request.method == 'GET':
            map_name = request.args.get('map_name', '')
            ok, payload = ros_node.get_waypoints(map_name)
            return jsonify(payload), (200 if ok else 400)
        data = request.get_json(silent=True) or {}
        map_name = data.get('map_name', '')
        ok, msg, clean = ros_node.save_waypoints(map_name, data)
        if not ok:
            return jsonify({'ok': False, 'message': msg}), 400
        return jsonify({'ok': True, 'message': msg, 'map_name': map_name, **clean})

    return app


def main(args=None):
    rclpy.init(args=args)
    node = WebControlNode()
    app = create_flask_app(node)

    flask_thread = threading.Thread(
        target=lambda: app.run(host=node.host, port=node.port, threaded=True, use_reloader=False),
        daemon=True,
    )
    flask_thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
