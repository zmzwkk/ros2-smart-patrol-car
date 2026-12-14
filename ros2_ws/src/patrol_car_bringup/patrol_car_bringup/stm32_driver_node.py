#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
STM32F103C6T6 串口底盘与 IMU 驱动节点 (ROS2 Humble)
- 订阅 /cmd_vel (geometry_msgs/Twist) 并以 20Hz 下发 8 字节协议帧 (0xAA 0x55 ... 0x0D) 给 STM32
- 后台线程接收 STM32 50Hz 上行 20 字节遥测帧 (0xAA 0x56 ... 0x0D)，自动进行开机静止零偏校准并发布 /imu/data_raw
- 支持无编码器模式下的开环 /odom 与 TF 发布开关 (使用 rf2o/EKF 时保持 False)
"""

import math
import struct
import threading
import time
import serial

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


FB_FRAME_LEN = 20
FB_HEAD = b'\xAA\x56'
FB_TAIL = 0x0D
VALID_IMU_FLIPS = {'none', 'flip_x', 'flip_y'}


def apply_imu_mount_flip(vx: float, vy: float, vz: float, mode: str) -> tuple:
    """对倒装 IMU 的三轴矢量做 180° 右手系翻转修正 (flip_x: 绕X翻, flip_y: 绕Y翻)。"""
    if mode == 'flip_x':
        return vx, -vy, -vz
    if mode == 'flip_y':
        return -vx, vy, -vz
    return vx, vy, vz


def apply_moving_turn_diff(
    vx: float,
    vth: float,
    moving_turn_gain: float = 2.2,
    blend_vx: float = 0.12,
    max_sent_vth: float = 5.6,
    inplace_turn_gain: float = 1.7,
    min_inplace_vth: float = 1.75,
    max_inplace_vth: float = 2.2,
) -> tuple:
    """四轮差速转向力矩补偿：原地旋转 (vx≈0) 限制在 [min_inplace_vth, max_inplace_vth] 区间，既克服静摩擦又避免转速过快导致激光打滑漂移。"""
    if abs(vth) < 1e-4:
        return vx, 0.0
    m_gain = max(1.0, float(moving_turn_gain))
    i_gain = max(1.0, float(inplace_turn_gain))
    alpha = min(1.0, abs(vx) / max(1e-3, float(blend_vx)))
    eff_gain = i_gain + alpha * (m_gain - i_gain)
    vth_out = vth * eff_gain
    if abs(vx) < 0.05 and abs(vth) >= 0.08:
        min_v = max(0.0, float(min_inplace_vth))
        max_v = max(0.0, float(max_inplace_vth))
        if min_v > 0.0 and abs(vth_out) < min_v:
            vth_out = math.copysign(min_v, vth)
        if max_v > 0.0:
            eff_max = max(min_v, max_v) if min_v > 0.0 else max_v
            vth_out = max(-eff_max, min(eff_max, vth_out))
    vth_out = max(-max_sent_vth, min(max_sent_vth, vth_out))
    return vx, vth_out


class YawRatePID:
    """基于 IMU 陀螺仪 Z 轴角速度闭环的前馈 + 抗积分饱和 PI 控制器。"""

    def __init__(
        self,
        ff: float = 1.5,
        kp: float = 1.5,
        ki: float = 5.5,
        max_out: float = 5.0,
    ):
        self.ff = float(ff)
        self.kp = float(kp)
        self.ki = float(ki)
        self.max_out = max(0.5, float(max_out))
        self._integral = 0.0
        self._last_sign = 0

    def reset(self):
        self._integral = 0.0
        self._last_sign = 0

    def update(
        self,
        target_vth: float,
        actual_wz: float,
        dt: float,
        ff=None,
        kp=None,
        ki=None,
        max_out=None,
    ) -> float:
        if abs(target_vth) < 0.05:
            self.reset()
            return 0.0

        eff_ff = self.ff if ff is None else float(ff)
        eff_kp = self.kp if kp is None else float(kp)
        eff_ki = self.ki if ki is None else max(0.0, float(ki))
        eff_max = self.max_out if max_out is None else max(0.3, float(max_out))

        sign = 1 if target_vth > 0.0 else -1
        if sign != self._last_sign:
            self._integral = 0.0
            self._last_sign = sign
        elif eff_ki > 1e-6:
            max_i = eff_max / eff_ki
            self._integral = max(-max_i, min(max_i, self._integral))

        dt = max(0.005, min(0.2, float(dt)))
        err = float(target_vth) - float(actual_wz)
        raw_p_ff = eff_ff * float(target_vth) + eff_kp * err
        candidate = raw_p_ff + eff_ki * self._integral

        lo, hi = (0.0, eff_max) if sign > 0 else (-eff_max, 0.0)
        if not (candidate >= hi and err > 0.0) and not (candidate <= lo and err < 0.0):
            self._integral += err * dt
            if eff_ki > 1e-6:
                max_i = eff_max / eff_ki
                self._integral = max(-max_i, min(max_i, self._integral))

        out = raw_p_ff + eff_ki * self._integral
        return max(lo, min(hi, out))


class Stm32DriverNode(Node):
    def __init__(self):
        super().__init__('stm32_driver_node')

        # 声明参数
        self.declare_parameter('serial_port', '/dev/stm32_car')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('max_linear_vel', 0.40)         # m/s
        self.declare_parameter('max_angular_vel', 1.80)        # rad/s
        self.declare_parameter('cmd_timeout', 0.5)             # s, 超时未收到 /cmd_vel 则下发 0 速
        self.declare_parameter('publish_open_loop_odom', False)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('publish_imu', True)
        self.declare_parameter('calibrate_gyro_samples', 100)  # 50Hz 下约 2 秒静止零偏校准
        self.declare_parameter('accel_scale', 9.80665 / 16384.0)
        self.declare_parameter('gyro_scale', (math.pi / 180.0) / 65.5)
        self.declare_parameter('reconnect_interval', 1.0)
        self.declare_parameter('imu_mount_flip', 'none')
        self.declare_parameter('moving_turn_gain', 2.2)
        self.declare_parameter('moving_turn_blend_vx', 0.12)
        self.declare_parameter('inplace_turn_gain', 1.7)
        self.declare_parameter('min_inplace_vth', 1.75)
        self.declare_parameter('max_inplace_vth', 2.2)
        self.declare_parameter('use_imu_turn_pid', True)
        self.declare_parameter('imu_feedback_topic', '/imu/data')
        self.declare_parameter('turn_pid_ff', 1.5)
        self.declare_parameter('turn_pid_kp', 1.5)
        self.declare_parameter('turn_pid_ki', 5.5)
        self.declare_parameter('turn_pid_max_vth', 5.0)
        self.declare_parameter('moving_turn_pid_ff', 1.2)
        self.declare_parameter('moving_turn_pid_kp', 0.9)
        self.declare_parameter('moving_turn_pid_ki', 1.8)
        self.declare_parameter('wheel_base_m', 0.16)
        self.declare_parameter('inner_wheel_min_mps', 0.015)
        self.declare_parameter('invert_angular_vel', True)
        self.declare_parameter('invert_spin_angular_vel', True)
        self.declare_parameter('invert_move_angular_vel', False)

        self.port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.baud = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.max_vx = self.get_parameter('max_linear_vel').get_parameter_value().double_value
        self.max_vth = self.get_parameter('max_angular_vel').get_parameter_value().double_value
        self.cmd_timeout = self.get_parameter('cmd_timeout').get_parameter_value().double_value
        self.pub_odom_flag = self.get_parameter('publish_open_loop_odom').get_parameter_value().bool_value
        self.odom_frame = self.get_parameter('odom_frame').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.imu_frame = self.get_parameter('imu_frame').get_parameter_value().string_value
        self.publish_imu = self.get_parameter('publish_imu').get_parameter_value().bool_value
        self.cal_samples = max(0, self.get_parameter('calibrate_gyro_samples').get_parameter_value().integer_value)
        self.accel_scale = self.get_parameter('accel_scale').get_parameter_value().double_value
        self.gyro_scale = self.get_parameter('gyro_scale').get_parameter_value().double_value
        self.reconnect_interval = max(
            0.2, self.get_parameter('reconnect_interval').get_parameter_value().double_value
        )
        raw_flip = (self.get_parameter('imu_mount_flip').get_parameter_value().string_value or 'none').strip().lower()
        if raw_flip not in VALID_IMU_FLIPS:
            self.get_logger().warn(f"Unknown imu_mount_flip='{raw_flip}', falling back to 'none'")
            raw_flip = 'none'
        self.imu_mount_flip = raw_flip
        if self.publish_imu and self.imu_mount_flip != 'none':
            self.get_logger().info(f'STM32 IMU mount flip active: {self.imu_mount_flip}')
        self.moving_turn_gain = max(
            1.0, self.get_parameter('moving_turn_gain').get_parameter_value().double_value
        )
        self.moving_turn_blend_vx = max(
            0.02, self.get_parameter('moving_turn_blend_vx').get_parameter_value().double_value
        )
        self.inplace_turn_gain = max(
            1.0, self.get_parameter('inplace_turn_gain').get_parameter_value().double_value
        )
        self.min_inplace_vth = max(
            0.0, self.get_parameter('min_inplace_vth').get_parameter_value().double_value
        )
        self.max_inplace_vth = max(
            0.0, self.get_parameter('max_inplace_vth').get_parameter_value().double_value
        )
        self.use_imu_turn_pid = self.get_parameter('use_imu_turn_pid').get_parameter_value().bool_value
        self.imu_feedback_topic = self.get_parameter('imu_feedback_topic').get_parameter_value().string_value
        turn_pid_ff = self.get_parameter('turn_pid_ff').get_parameter_value().double_value
        turn_pid_kp = self.get_parameter('turn_pid_kp').get_parameter_value().double_value
        turn_pid_ki = self.get_parameter('turn_pid_ki').get_parameter_value().double_value
        turn_pid_max_vth = self.get_parameter('turn_pid_max_vth').get_parameter_value().double_value
        self.moving_turn_pid_ff = self.get_parameter('moving_turn_pid_ff').get_parameter_value().double_value
        self.moving_turn_pid_kp = self.get_parameter('moving_turn_pid_kp').get_parameter_value().double_value
        self.moving_turn_pid_ki = self.get_parameter('moving_turn_pid_ki').get_parameter_value().double_value
        self.wheel_base_m = max(0.04, self.get_parameter('wheel_base_m').get_parameter_value().double_value)
        self.inner_wheel_min_mps = max(0.0, self.get_parameter('inner_wheel_min_mps').get_parameter_value().double_value)
        self.turn_pid = YawRatePID(
            ff=turn_pid_ff,
            kp=turn_pid_kp,
            ki=turn_pid_ki,
            max_out=turn_pid_max_vth,
        )
        self._imu_wz = 0.0
        self._last_imu_fb_time = 0.0
        self._last_ctrl_mono = time.monotonic()
        self._last_turn_log_time = 0.0
        self.invert_angular_vel = self.get_parameter('invert_angular_vel').get_parameter_value().bool_value
        self.invert_spin_angular_vel = self.get_parameter('invert_spin_angular_vel').get_parameter_value().bool_value
        self.invert_move_angular_vel = self.get_parameter('invert_move_angular_vel').get_parameter_value().bool_value
        self.get_logger().info(
            f'Turn compensation: moving_gain={self.moving_turn_gain:.2f} '
            f'(blend_vx={self.moving_turn_blend_vx:.2f}), '
            f'inplace_gain={self.inplace_turn_gain:.2f}, '
            f'inplace_vth=[{self.min_inplace_vth:.2f}, {self.max_inplace_vth:.2f}], '
            f'imu_turn_pid={self.use_imu_turn_pid} '
            f'(ff={turn_pid_ff:.2f}, kp={turn_pid_kp:.2f}, ki={turn_pid_ki:.2f}, max={turn_pid_max_vth:.2f}), '
            f'moving_pid=(ff={self.moving_turn_pid_ff:.2f}, kp={self.moving_turn_pid_kp:.2f}, ki={self.moving_turn_pid_ki:.2f}), '
            f'wheel_base={self.wheel_base_m:.3f}, inner_min={self.inner_wheel_min_mps:.3f}, '
            f'invert_spin={self.invert_spin_angular_vel}, invert_move={self.invert_move_angular_vel}'
        )

        # 串口与读写锁
        self.ser = None
        self.ser_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._rx_thread = None
        self._last_reconnect_attempt = 0.0
        self._last_warn_time = 0.0
        self._has_connected_once = False

        self._try_open_serial(force=True)

        # 陀螺仪开机零偏校准状态
        self._cal_count = 0
        self._cal_sum = [0.0, 0.0, 0.0]
        self._gyro_bias = [0.0, 0.0, 0.0]
        self._cal_done = (self.cal_samples == 0)
        if self.publish_imu and not self._cal_done:
            self.get_logger().info(
                f'IMU gyro bias calibration started ({self.cal_samples} samples, ~{self.cal_samples * 0.02:.1f}s) - KEEP ROBOT STILL!'
            )

        # 当前目标速度
        self.target_vx = 0.0
        self.target_vth = 0.0
        self.last_cmd_time = self.get_clock().now()

        # 开环里程计状态 (仅当 publish_open_loop_odom=True 时发布)
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.last_odom_time = self.get_clock().now()

        # ROS2 订阅与发布
        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        if self.use_imu_turn_pid:
            self.sub_imu_fb = self.create_subscription(
                Imu, self.imu_feedback_topic, self.imu_feedback_callback, qos_profile_sensor_data
            )
        if self.pub_odom_flag:
            self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
            self.tf_broadcaster = TransformBroadcaster(self)
        if self.publish_imu:
            self.pub_imu = self.create_publisher(Imu, '/imu/data_raw', 50)

        # 启动串口接收守护线程 (即使初始未连接也常驻，重连后自动恢复读取)
        self._rx_thread = threading.Thread(target=self.serial_read_loop, daemon=True)
        self._rx_thread.start()

        # 20Hz 定时下发心跳与速度帧 (配合 STM32 500ms 断联保护)
        self.timer = self.create_timer(0.05, self.control_loop)

    def _log_warn_throttled(self, msg: str, interval: float = 3.0):
        now = time.monotonic()
        if (now - self._last_warn_time) >= interval:
            self._last_warn_time = now
            self.get_logger().warn(msg)

    def _close_serial_locked(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def _mark_serial_broken(self, reason: str):
        with self.ser_lock:
            was_open = self.ser is not None
            self._close_serial_locked()
        if was_open:
            self._last_warn_time = time.monotonic()
            self.get_logger().warn(f'{reason} — closing port and will auto-reconnect')
        else:
            self._log_warn_throttled(reason, 3.0)

    def _try_open_serial(self, force: bool = False) -> bool:
        now = time.monotonic()
        if not force and (now - self._last_reconnect_attempt) < self.reconnect_interval:
            return False
        self._last_reconnect_attempt = now

        try:
            new_ser = serial.Serial(self.port, self.baud, timeout=0.05, write_timeout=0.1)
        except (serial.SerialException, OSError) as e:
            self._log_warn_throttled(f'Failed to open serial {self.port}: {e}', interval=5.0)
            return False

        with self.ser_lock:
            self._close_serial_locked()
            self.ser = new_ser

        if self._has_connected_once:
            self.get_logger().info(f'Reconnected to STM32 on {self.port} @ {self.baud}')
        else:
            self.get_logger().info(f'Connected to STM32 on {self.port} @ {self.baud}')
        self._has_connected_once = True
        return True

    def cmd_vel_callback(self, msg: Twist):
        self.target_vx = max(-self.max_vx, min(self.max_vx, msg.linear.x))
        self.target_vth = max(-self.max_vth, min(self.max_vth, msg.angular.z))
        self.last_cmd_time = self.get_clock().now()

    def imu_feedback_callback(self, msg: Imu):
        wz = msg.angular_velocity.z
        if math.isfinite(wz):
            self._imu_wz = float(wz)
            self._last_imu_fb_time = time.monotonic()

    def send_cmd_to_stm32(self, vx: float, vth: float):
        vx_mm = max(-32768, min(32767, int(round(vx * 1000.0))))
        vth_mrad = max(-32768, min(32767, int(round(vth * 1000.0))))

        payload = struct.pack('>hh', vx_mm, vth_mrad)
        checksum = sum(payload) & 0xFF
        frame = bytes([0xAA, 0x55]) + payload + bytes([checksum, 0x0D])
        err_msg = None
        with self.ser_lock:
            if self.ser is None or not self.ser.is_open:
                return
            try:
                self.ser.write(frame)
            except (serial.SerialException, OSError) as e:
                self._close_serial_locked()
                err_msg = f'Serial write error (will auto-reconnect): {e}'
        if err_msg is not None:
            self._log_warn_throttled(err_msg, interval=3.0)

    def serial_read_loop(self):
        rx_buf = bytearray()
        while not self._stop_event.is_set():
            if not self.publish_imu:
                rx_buf.clear()
                err_reason = None
                with self.ser_lock:
                    ser = self.ser
                    if ser is not None and ser.is_open:
                        try:
                            ser.reset_input_buffer()
                        except (serial.SerialException, OSError) as e:
                            err_reason = f'Serial reset_input_buffer error: {e}'
                if err_reason is not None:
                    self._mark_serial_broken(err_reason)
                self._stop_event.wait(0.5)
                continue

            with self.ser_lock:
                ser = self.ser
            if ser is None or not ser.is_open:
                rx_buf.clear()
                self._stop_event.wait(0.2)
                continue
            try:
                waiting = ser.in_waiting
                chunk = ser.read(waiting if waiting >= FB_FRAME_LEN else FB_FRAME_LEN)
            except (serial.SerialException, OSError, ValueError, TypeError) as e:
                if not self._stop_event.is_set():
                    self._mark_serial_broken(f'Serial read error: {e}')
                rx_buf.clear()
                self._stop_event.wait(0.2)
                continue

            if not chunk:
                continue
            rx_buf.extend(chunk)

            while len(rx_buf) >= FB_FRAME_LEN:
                head_idx = rx_buf.find(FB_HEAD)
                if head_idx < 0:
                    # 保留最后一个字节，防止跨包出现 0xAA
                    if rx_buf[-1] == 0xAA:
                        rx_buf = rx_buf[-1:]
                    else:
                        rx_buf.clear()
                    break

                if head_idx > 0:
                    del rx_buf[:head_idx]

                if len(rx_buf) < FB_FRAME_LEN:
                    break

                frame = bytes(rx_buf[:FB_FRAME_LEN])
                checksum = sum(frame[2:18]) & 0xFF
                if frame[19] == FB_TAIL and frame[18] == checksum:
                    del rx_buf[:FB_FRAME_LEN]
                    self.handle_telemetry_frame(frame[2:18])
                else:
                    # 校验失败则丢弃当前伪帧头，向后滑窗重同步
                    del rx_buf[:2]

    def handle_telemetry_frame(self, payload: bytes):
        if not self.publish_imu:
            return

        _vx_mm, _vth_mrad, ax, ay, az, gx, gy, gz = struct.unpack('>hhhhhhhh', payload)

        if not self._cal_done:
            self._cal_sum[0] += gx
            self._cal_sum[1] += gy
            self._cal_sum[2] += gz
            self._cal_count += 1
            if self._cal_count >= self.cal_samples:
                self._gyro_bias = [s / self._cal_count for s in self._cal_sum]
                self._cal_done = True
                self.get_logger().info(
                    f'IMU gyro calibration complete. Bias (raw): '
                    f'gx={self._gyro_bias[0]:.2f}, gy={self._gyro_bias[1]:.2f}, gz={self._gyro_bias[2]:.2f}'
                )
            return

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame

        msg.orientation_covariance[0] = -1.0

        wx = (gx - self._gyro_bias[0]) * self.gyro_scale
        wy = (gy - self._gyro_bias[1]) * self.gyro_scale
        wz = (gz - self._gyro_bias[2]) * self.gyro_scale
        wx, wy, wz = apply_imu_mount_flip(wx, wy, wz, self.imu_mount_flip)
        msg.angular_velocity.x = wx
        msg.angular_velocity.y = wy
        msg.angular_velocity.z = wz
        msg.angular_velocity_covariance = [
            0.0004, 0.0, 0.0,
            0.0, 0.0004, 0.0,
            0.0, 0.0, 0.0004
        ]

        lx, ly, lz = apply_imu_mount_flip(
            ax * self.accel_scale, ay * self.accel_scale, az * self.accel_scale, self.imu_mount_flip
        )
        msg.linear_acceleration.x = lx
        msg.linear_acceleration.y = ly
        msg.linear_acceleration.z = lz
        msg.linear_acceleration_covariance = [
            0.04, 0.0, 0.0,
            0.0, 0.04, 0.0,
            0.0, 0.0, 0.04
        ]

        self.pub_imu.publish(msg)

    def control_loop(self):
        with self.ser_lock:
            need_open = self.ser is None or not self.ser.is_open
        if need_open:
            self._try_open_serial()

        now = self.get_clock().now()
        now_mono = time.monotonic()
        dt_ctrl = now_mono - self._last_ctrl_mono
        self._last_ctrl_mono = now_mono

        dt_cmd = (now - self.last_cmd_time).nanoseconds * 1e-9
        if dt_cmd > self.cmd_timeout:
            vx, vth = 0.0, 0.0
        else:
            vx, vth = self.target_vx, self.target_vth

        is_moving = abs(vx) >= 0.05
        imu_fresh = (
            self.use_imu_turn_pid
            and self._last_imu_fb_time > 0.0
            and (now_mono - self._last_imu_fb_time) < 0.25
        )
        if imu_fresh:
            if is_moving:
                tx_vx = vx
                half_base = max(0.02, self.wheel_base_m * 0.5)
                no_rev_max = max(0.6, (abs(vx) - self.inner_wheel_min_mps) / half_base)
                eff_max = min(self.turn_pid.max_out, no_rev_max)
                tx_vth = self.turn_pid.update(
                    vth,
                    self._imu_wz,
                    dt_ctrl,
                    ff=self.moving_turn_pid_ff,
                    kp=self.moving_turn_pid_kp,
                    ki=self.moving_turn_pid_ki,
                    max_out=eff_max,
                )
            else:
                tx_vx = 0.0 if abs(vth) >= 0.08 else vx
                tx_vth = self.turn_pid.update(vth, self._imu_wz, dt_ctrl)
        else:
            self.turn_pid.reset()
            tx_vx, tx_vth = apply_moving_turn_diff(
                vx,
                vth,
                self.moving_turn_gain,
                self.moving_turn_blend_vx,
                inplace_turn_gain=self.inplace_turn_gain,
                min_inplace_vth=self.min_inplace_vth,
                max_inplace_vth=self.max_inplace_vth,
            )
            if not is_moving and abs(vth) >= 0.08:
                tx_vx = 0.0
        invert_now = self.invert_move_angular_vel if is_moving else self.invert_spin_angular_vel
        sent_vth = -tx_vth if invert_now else tx_vth
        self.send_cmd_to_stm32(tx_vx, sent_vth)

        if (abs(vx) >= 0.03 or abs(vth) >= 0.08) and (now_mono - self._last_turn_log_time) >= 1.0:
            self._last_turn_log_time = now_mono
            mode = 'move' if is_moving else 'spin'
            self.get_logger().info(
                f'Turn loop: mode={mode}, target_vx={vx:+.2f}, target_vth={vth:+.2f}, imu_wz={self._imu_wz:+.2f}, '
                f'tx_vth={tx_vth:+.2f}, sent_vth={sent_vth:+.2f}, imu_fresh={imu_fresh}'
            )

        if self.pub_odom_flag:
            dt = (now - self.last_odom_time).nanoseconds * 1e-9
            self.last_odom_time = now
            self.publish_open_loop_odom(now, dt, vx, vth)

    def publish_open_loop_odom(self, now, dt: float, vx: float, vth: float):
        self.x += vx * math.cos(self.th) * dt
        self.y += vx * math.sin(self.th) * dt
        self.th += vth * dt

        qz = math.sin(self.th * 0.5)
        qw = math.cos(self.th * 0.5)

        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = vth
        self.pub_odom.publish(odom)

    def destroy_node(self):
        self._stop_event.set()
        self.send_cmd_to_stm32(0.0, 0.0)
        if self._rx_thread is not None and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=0.5)
        with self.ser_lock:
            if self.ser is not None and self.ser.is_open:
                self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Stm32DriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
