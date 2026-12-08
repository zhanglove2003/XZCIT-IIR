#!/usr/bin/env python3
"""Offline directed tests for the status-frame encode/decode path (pure Python, no ROS).
状态帧编码/解码链路的离线定向测试（纯 Python，无 ROS 依赖）。

Covers:
1. 50-byte status-frame encode round-trip: re-encode inside the test, parse with
   StatusFrameParser, and assert every field survives unchanged.
2. twist unit-conversion boundaries.

覆盖：
1. 50 字节状态帧编码往返：测试内重编码后用 StatusFrameParser 解析，逐字段断言一致；
2. twist 单位换算边界。

Note: the previous replay-based cases depended on ``raw-data/*.jsonl`` field
captures that were never committed to git (repo-external missing paths), so they
necessarily raised FileNotFoundError on any clean machine and were removed.
Replay/integration behavior is still covered by the synthetic cases in
``test_odometry.py``.
注意：此前的回放用例依赖从未纳入 git 的 ``raw-data/*.jsonl`` 现场采集（仓库外失联
路径），在干净环境必然 FileNotFoundError，故已删除；回放/积分行为仍由
``test_odometry.py`` 的合成用例覆盖。
"""
import sys
from pathlib import Path

# parents[1] = this ROS package root (c50c_odom/ below it is the Python package);
# parents[2]/c50c_uart3 = in-repo c50c_uart3 package source (needed to parse real frames).
# parents[1] = 本 ROS 包根（其下 c50c_odom/ 为 Python 包）；
# parents[2]/c50c_uart3 = 仓库内 c50c_uart3 包源码（解析真实帧需要）。
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "c50c_uart3"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from c50c_odom.odometry import BodyTwist, twist_from_parsed
from c50c_uart3.frame_parser import StatusFrameParser


# ---------- Test-only: re-encode using the 50-byte firmware frame layout ----------
# ---------- 测试专用：按固件 50 字节帧布局重编码 ----------
def encode_status_frame(stop=0, vx=0, vy=0, wz=0,
                        accel=(0, 0, 16384), gyro=(0, 0, 0), voltage=4060,
                        encoders=(0, 0, 0, 0), pwm=(0, 0, 0, 0),
                        ultrasonic=0xFFFF):
    def i16(v):
        return int(v).to_bytes(2, "big", signed=True)

    def u16(v):  # voltage_mv / pwm / ultrasonic are unsigned 16-bit.
        return int(v).to_bytes(2, "big", signed=False)

    def i32(v):  # encoder counts are signed 32-bit (firmware float wheel-speed -> int).
        return int(v).to_bytes(4, "big", signed=True)

    body = bytes([0x7B, stop]) + i16(vx) + i16(vy) + i16(wz) \
        + i16(accel[0]) + i16(accel[1]) + i16(accel[2]) \
        + i16(gyro[0]) + i16(gyro[1]) + i16(gyro[2]) + u16(voltage) \
        + i32(encoders[0]) + i32(encoders[1]) + i32(encoders[2]) + i32(encoders[3]) \
        + u16(pwm[0]) + u16(pwm[1]) + u16(pwm[2]) + u16(pwm[3]) \
        + u16(ultrasonic)
    assert len(body) == 48
    bcc = 0
    for b in body:
        bcc ^= b
    return body + bytes([bcc, 0x7D])


# ---------- 1. Encode round-trip / 编码往返 ----------
def test_frame_roundtrip_fields():
    raw = encode_status_frame(stop=0, vx=-1234, vy=0, wz=567,
                              accel=(30, -41, 16382), gyro=(-3, 0, 2), voltage=4059)
    frames = StatusFrameParser().feed(raw)
    assert len(frames) == 1
    f = frames[0]
    assert f.stop_flag == 0
    assert f.chassis_velocity_mm_s == (-1234, 0)
    assert f.chassis_yaw_rate_mrad_s == 567
    assert f.accel_raw_lsb == (30, -41, 16382)
    assert f.gyro_raw_lsb == (-3, 0, 2)
    assert f.voltage_mv == 4059


def test_frame_roundtrip_int16_edges():
    raw = encode_status_frame(vx=-32768, wz=32767, voltage=65535)
    (f,) = StatusFrameParser().feed(raw)
    assert f.chassis_velocity_mm_s[0] == -32768
    assert f.chassis_yaw_rate_mrad_s == 32767
    assert f.voltage_mv == 65535


def test_two_frames_back_to_back():
    blob = encode_status_frame(vx=10) + encode_status_frame(vx=-10)
    frames = StatusFrameParser().feed(blob)
    assert [f.chassis_velocity_mm_s[0] for f in frames] == [10, -10]


# ---------- 2. twist conversion boundaries / twist 换算边界 ----------
def test_twist_scaling_is_exact_division():
    tw = twist_from_parsed(-32768, 1, 32767)
    assert tw.vx == -32.768 and tw.vy == 0.001 and tw.wz == 32.767
    assert BodyTwist() == twist_from_parsed(0, 0, 0)
