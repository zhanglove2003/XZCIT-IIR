"""Byte-level checksums for the chassis UART protocol."""
from __future__ import annotations


def check_bcc(data: bytes | bytearray | memoryview) -> int:
    """XOR the bytes selected by the caller, as in firmware ``Check_BCC``.

    与固件 ``Check_BCC`` 一致，逐字节异或。各帧自行指定校验范围。
    """
    checksum = 0
    for byte in data:
        checksum ^= byte
    return checksum
