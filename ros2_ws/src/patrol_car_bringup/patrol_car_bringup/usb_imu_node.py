#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Type-C USB 串口 IMU 驱动节点 (ROS2 Humble, 0x7E 0x23 协议)
- 支持指定波特率或自动探测 [115200, 9600, 921600]
- 可选下发输出频率指令 (10~100Hz)
- 开机静止陀螺仪零偏校准后发布 sensor_msgs/Imu 到 /imu/data_raw
"""

import threading
import time
import serial

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

from patrol_car_bringup.yb_imu_protocol import (
    ACCEL_SCALE,
    FUNC_BARO,
    FUNC_EULER,
    FUNC_QUAT,
    FUNC_RAW,
    FUNC_VERSION,
    GYRO_SCALE,
    build_set_rate_cmd,
    extract_frames,
    parse_raw_frame,
)

PROBE_BAUDRATES = (115200, 9600, 921600)
PROBE_WINDOW_SEC = 1.5
VALID_IMU_FLIPS = {'none', 'flip_x', 'flip_y'}


def apply_imu_mount_flip(vx: float, vy: float, vz: float, mode: str) -> tuple:
    """对倒装 IMU 的三轴矢量做 180° 右手系翻转修正 (flip_x: 绕X翻, flip_y: 绕Y翻)。"""
    if mode == 'flip_x':
        return vx, -vy, -vz
    if mode == 'flip_y':
        return -vx, vy, -vz
    return vx, vy, vz


class UsbImuNode(Node):
    """Type-C USB 串口 IMU ROS2 驱动节点。"""

    def __init__(self):
        super().__init__('usb_imu_node')

        self.declare_parameter('serial_port', '/dev/imu_usb')
        self.declare_parameter('baudrate', 0)
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('output_rate_hz', 50)
        self.declare_parameter('calibrate_gyro_samples', 50)
        self.declare_parameter('imu_mount_flip', 'none')

        self.port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        self.imu_frame = self.get_parameter('imu_frame').get_parameter_value().string_value
        self.output_rate_hz = self.get_parameter('output_rate_hz').get_parameter_value().integer_value
        self.cal_samples = max(
            0, self.get_parameter('calibrate_gyro_samples').get_parameter_value().integer_value
        )
        raw_flip = (self.get_parameter('imu_mount_flip').get_parameter_value().string_value or 'none').strip().lower()
        if raw_flip not in VALID_IMU_FLIPS:
            self.get_logger().warn(f"Unknown imu_mount_flip='{raw_flip}', falling back to 'none'")
            raw_flip = 'none'
        self.imu_mount_flip = raw_flip
        if self.imu_mount_flip != 'none':
            self.get_logger().info(f'USB IMU mount flip active: {self.imu_mount_flip}')

        self.ser = None
        self.ser_lock = threading.Lock()
        self._stop_event = threading.Event()

        self._cal_count = 0
        self._cal_sum = [0.0, 0.0, 0.0]
        self._gyro_bias = [0.0, 0.0, 0.0]
        self._cal_done = self.cal_samples == 0
        self._version_logged = False

        if not self._cal_done:
            self.get_logger().info(
                f'USB IMU gyro bias calibration started ({self.cal_samples} samples) - KEEP ROBOT STILL!'
            )

        self.pub_imu = self.create_publisher(Imu, '/imu/data_raw', 50)
        self._rx_thread = threading.Thread(target=self.serial_read_loop, daemon=True)
        self._rx_thread.start()

    def _open_serial(self, baud: int) -> bool:
        """打开指定波特率的串口。"""
        self._close_serial()
        try:
            ser = serial.Serial(self.port, baud, timeout=0.02)
            with self.ser_lock:
                self.ser = ser
            return True
        except serial.SerialException as exc:
            self.get_logger().warn(f'Failed to open USB IMU {self.port} @ {baud}: {exc}')
            return False

    def _close_serial(self):
        """安全关闭当前串口句柄。"""
        with self.ser_lock:
            if self.ser is not None:
                try:
                    if self.ser.is_open:
                        self.ser.close()
                except serial.SerialException:
                    pass
                self.ser = None

    def _send_rate_if_enabled(self):
        """当 output_rate_hz 在 [10, 100] 时下发输出频率设置指令。"""
        if not (10 <= self.output_rate_hz <= 100):
            return
        cmd = build_set_rate_cmd(self.output_rate_hz)
        try:
            with self.ser_lock:
                if self.ser is not None and self.ser.is_open:
                    self.ser.write(cmd)
            self.get_logger().info(f'Configured USB IMU output rate: {self.output_rate_hz} Hz')
        except serial.SerialException as exc:
            self.get_logger().warn(f'Failed to configure USB IMU rate: {exc}')

    def _read_chunk(self) -> bytes:
        """从串口读取可用字节。"""
        with self.ser_lock:
            ser = self.ser
        if ser is None or not ser.is_open:
            raise serial.SerialException('Serial port not open')
        waiting = ser.in_waiting
        return ser.read(waiting if waiting >= 32 else 32)

    def _probe_baudrate(self) -> int:
        """自动探测候选波特率，收到任意有效协议帧即锁定并返回该波特率。"""
        while not self._stop_event.is_set():
            for baud in PROBE_BAUDRATES:
                if self._stop_event.is_set():
                    return 0
                if not self._open_serial(baud):
                    time.sleep(0.5)
                    continue

                self.get_logger().info(f'Probing USB IMU on {self.port} @ {baud}...')
                rx_buf = bytearray()
                deadline = time.monotonic() + PROBE_WINDOW_SEC
                while not self._stop_event.is_set() and time.monotonic() < deadline:
                    try:
                        chunk = self._read_chunk()
                    except serial.SerialException:
                        break
                    if not chunk:
                        continue
                    rx_buf.extend(chunk)
                    frames = extract_frames(rx_buf)
                    if frames:
                        self.get_logger().info(f'Locked USB IMU on {self.port} @ {baud}')
                        self._send_rate_if_enabled()
                        for func_id, payload in frames:
                            self._handle_frame(func_id, payload)
                        return baud

                self._close_serial()
        return 0

    def serial_read_loop(self):
        """后台串口读取主循环，支持自动波特率探测与异常重连。"""
        locked_baud = self.baudrate if self.baudrate > 0 else 0

        while not self._stop_event.is_set():
            if locked_baud <= 0:
                locked_baud = self._probe_baudrate()
                if locked_baud <= 0:
                    break
            else:
                if not self._open_serial(locked_baud):
                    time.sleep(1.0)
                    continue
                self.get_logger().info(f'Connected to USB IMU on {self.port} @ {locked_baud}')
                self._send_rate_if_enabled()

            rx_buf = bytearray()
            while not self._stop_event.is_set():
                try:
                    chunk = self._read_chunk()
                except serial.SerialException as exc:
                    if not self._stop_event.is_set():
                        self.get_logger().warn(f'USB IMU serial error: {exc}')
                    break

                if not chunk:
                    continue
                rx_buf.extend(chunk)
                for func_id, payload in extract_frames(rx_buf):
                    self._handle_frame(func_id, payload)

            self._close_serial()
            if not self._stop_event.is_set():
                time.sleep(0.5)

    def _handle_frame(self, func_id: int, payload: bytes):
        """分发并处理已校验的协议帧。"""
        if func_id == FUNC_RAW:
            parsed = parse_raw_frame(payload)
            if parsed is not None:
                self._publish_raw_imu(*parsed)
        elif func_id == FUNC_VERSION and len(payload) == 3 and not self._version_logged:
            self._version_logged = True
            self.get_logger().info(
                f'USB IMU firmware version: {payload[0]}.{payload[1]}.{payload[2]}'
            )
        elif func_id in (FUNC_QUAT, FUNC_EULER, FUNC_BARO):
            pass

    def _publish_raw_imu(
        self,
        ax: int, ay: int, az: int,
        gx: int, gy: int, gz: int,
        _mx: int, _my: int, _mz: int,
    ):
        """执行陀螺仪零偏校准并发布 /imu/data_raw。"""
        if not self._cal_done:
            self._cal_sum[0] += gx
            self._cal_sum[1] += gy
            self._cal_sum[2] += gz
            self._cal_count += 1
            if self._cal_count >= self.cal_samples:
                self._gyro_bias = [s / self._cal_count for s in self._cal_sum]
                self._cal_done = True
                self.get_logger().info(
                    f'USB IMU gyro calibration complete. Bias (raw): '
                    f'gx={self._gyro_bias[0]:.2f}, gy={self._gyro_bias[1]:.2f}, gz={self._gyro_bias[2]:.2f}'
                )
            return

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.imu_frame
        msg.orientation_covariance[0] = -1.0

        wx = (gx - self._gyro_bias[0]) * GYRO_SCALE
        wy = (gy - self._gyro_bias[1]) * GYRO_SCALE
        wz = (gz - self._gyro_bias[2]) * GYRO_SCALE
        wx, wy, wz = apply_imu_mount_flip(wx, wy, wz, self.imu_mount_flip)
        msg.angular_velocity.x = wx
        msg.angular_velocity.y = wy
        msg.angular_velocity.z = wz
        msg.angular_velocity_covariance = [
            0.0004, 0.0, 0.0,
            0.0, 0.0004, 0.0,
            0.0, 0.0, 0.0004,
        ]

        lx, ly, lz = apply_imu_mount_flip(
            ax * ACCEL_SCALE, ay * ACCEL_SCALE, az * ACCEL_SCALE, self.imu_mount_flip
        )
        msg.linear_acceleration.x = lx
        msg.linear_acceleration.y = ly
        msg.linear_acceleration.z = lz
        msg.linear_acceleration_covariance = [
            0.04, 0.0, 0.0,
            0.0, 0.04, 0.0,
            0.0, 0.0, 0.04,
        ]

        self.pub_imu.publish(msg)

    def destroy_node(self):
        self._stop_event.set()
        if self._rx_thread is not None and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=0.5)
        self._close_serial()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UsbImuNode()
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
