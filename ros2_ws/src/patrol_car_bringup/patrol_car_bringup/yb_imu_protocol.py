#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Yahboom Type-C USB 串口 IMU (0x7E 0x23 协议) 纯 Python 帧解析与构帧模块
"""

import math
import struct
from typing import List, Optional, Tuple

FRAME_HEAD = b'\x7E\x23'
MIN_FRAME_LEN = 5
MAX_FRAME_LEN = 64

FUNC_VERSION = 0x01
FUNC_RAW = 0x04
FUNC_QUAT = 0x16
FUNC_EULER = 0x26
FUNC_BARO = 0x32
FUNC_SET_RATE = 0x60

GRAVITY = 9.80665
ACCEL_SCALE = (16.0 / 32767.0) * GRAVITY
GYRO_SCALE = (2000.0 / 32767.0) * (math.pi / 180.0)
MAG_SCALE = 800.0 / 32767.0


def compute_checksum(data: bytes) -> int:
    """计算协议校验位: 从包头1 (0x7E) 累加至校验位前所有字节，取低 8 位。"""
    return sum(data) & 0xFF


def build_frame(func: int, payload: bytes = b'') -> bytes:
    """构造完整协议帧: [0x7E, 0x23, length, func, *payload, checksum]。"""
    length = 4 + len(payload) + 1
    body = bytes([0x7E, 0x23, length, func & 0xFF]) + payload
    return body + bytes([compute_checksum(body)])


def build_set_rate_cmd(freq_hz: int) -> bytes:
    """构造设置输出频率命令 (有效范围 10~100 Hz)。"""
    freq = max(10, min(100, int(freq_hz)))
    return build_frame(FUNC_SET_RATE, bytes([freq, 0x5F]))


def extract_frames(rx_buf: bytearray) -> List[Tuple[int, bytes]]:
    """
    从接收缓冲区流式提取所有校验通过的数据帧，原地移除已消费或无效字节。
    返回 [(func_id, payload_bytes), ...]。
    """
    frames: List[Tuple[int, bytes]] = []

    while len(rx_buf) >= MIN_FRAME_LEN:
        head_idx = rx_buf.find(FRAME_HEAD)
        if head_idx < 0:
            if rx_buf and rx_buf[-1] == 0x7E:
                del rx_buf[:-1]
            else:
                rx_buf.clear()
            break

        if head_idx > 0:
            del rx_buf[:head_idx]

        if len(rx_buf) < 3:
            break

        frame_len = rx_buf[2]
        if frame_len < MIN_FRAME_LEN or frame_len > MAX_FRAME_LEN:
            del rx_buf[:2]
            continue

        if len(rx_buf) < frame_len:
            break

        frame = bytes(rx_buf[:frame_len])
        if compute_checksum(frame[:-1]) == frame[-1]:
            del rx_buf[:frame_len]
            frames.append((frame[3], frame[4:-1]))
        else:
            del rx_buf[:2]

    return frames


def parse_raw_frame(payload: bytes) -> Optional[Tuple[int, ...]]:
    """解析 0x04 原始 9 轴数据 (18 字节小端 int16)。"""
    if len(payload) != 18:
        return None
    return struct.unpack('<hhhhhhhhh', payload)


def parse_quat_frame(payload: bytes) -> Optional[Tuple[float, float, float, float]]:
    """解析 0x16 四元数数据 (16 字节小端 float: qw, qx, qy, qz)。"""
    if len(payload) != 16:
        return None
    return struct.unpack('<ffff', payload)
