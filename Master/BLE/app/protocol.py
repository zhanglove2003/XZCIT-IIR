"""BLE GATT protocol constants, framing, and payload codecs.
BLE GATT 协议常量、分片与报文编解码。

This module is standard-library only so the framing and codec logic can be
unit-tested offline without BlueZ or D-Bus.
本模块仅使用标准库，使分片与编解码逻辑可在无 BlueZ/D-Bus 环境下离线单测。
"""

from __future__ import annotations

import json

SERVICE_UUID = '5f0c0001-9d2a-4e6b-8c3f-0a1b2c3d4e5f'
CHAR_STATUS_UUID = '5f0c0002-9d2a-4e6b-8c3f-0a1b2c3d4e5f'
CHAR_WIFI_SCAN_UUID = '5f0c0003-9d2a-4e6b-8c3f-0a1b2c3d4e5f'
CHAR_WIFI_CONFIG_UUID = '5f0c0004-9d2a-4e6b-8c3f-0a1b2c3d4e5f'
CHAR_PROV_RESULT_UUID = '5f0c0005-9d2a-4e6b-8c3f-0a1b2c3d4e5f'

BLE_PROTO_VER = 1
DEFAULT_MAX_PAYLOAD = 2048
DEFAULT_NAME_PREFIX = 'XZCIT-IIR-'

# Fragment header bytes: MORE means another fragment follows, LAST terminates.
# 分片首字节：MORE 表示后续还有，LAST 表示末片。
_FLAG_MORE = 0x01
_FLAG_LAST = 0x00


class ProtocolError(Exception):
    """Base class for BLE protocol errors.
    BLE 协议错误基类。
    """


class PayloadTooLarge(ProtocolError):
    """Raised when reassembly would exceed the configured payload limit.
    重组后超过配置载荷上限时抛出。
    """


class FragmentError(ProtocolError):
    """Raised for an empty or malformed fragment.
    空分片或非法分片时抛出。
    """


class InvalidJson(ProtocolError):
    """Raised when a reassembled payload is not a JSON object.
    重组载荷不是 JSON object 时抛出。
    """


class ChunkAssembler:
    """Reassemble MORE/LAST fragments into one UTF-8 JSON payload.
    将 MORE/LAST 分片重组为一段 UTF-8 JSON 载荷。

    ``feed`` returns ``None`` until a LAST fragment arrives, then returns the
    complete payload and resets the buffer.
    ``feed`` 在收到 LAST 前返回 ``None``，收到 LAST 后返回完整载荷并清空缓冲。
    """

    def __init__(self, max_payload: int = DEFAULT_MAX_PAYLOAD):
        self._max_payload = max(1, int(max_payload))
        self._buffer = bytearray()

    def reset(self) -> None:
        """Drop any partial payload.
        丢弃未完成载荷。
        """
        self._buffer.clear()

    def feed(self, chunk: bytes) -> bytes | None:
        """Accept one fragment and return the full payload on the LAST chunk.
        接收一个分片，在末片时返回完整载荷。
        """
        if not chunk:
            self.reset()
            raise FragmentError('empty fragment')
        flag = chunk[0]
        if flag not in (_FLAG_MORE, _FLAG_LAST):
            self.reset()
            raise FragmentError('invalid fragment flag')
        body = chunk[1:]
        if not body:
            self.reset()
            raise FragmentError('empty fragment body')
        if len(self._buffer) + len(body) > self._max_payload:
            # Reset so a rejected oversized write cannot poison the next one.
            # 复位缓冲，避免一次超限写入污染下一次写入。
            self.reset()
            raise PayloadTooLarge('payload too large')
        self._buffer.extend(body)
        if flag == _FLAG_LAST:
            payload = bytes(self._buffer)
            self.reset()
            return payload
        return None


def _encode(obj: dict) -> bytes:
    # Compact JSON keeps BLE notifications small; non-ASCII stays as UTF-8.
    # 紧凑 JSON 降低 BLE 通知体积；非 ASCII 按 UTF-8 编码。
    return json.dumps(obj, separators=(',', ':'), ensure_ascii=False).encode('utf-8')


def encode_status(d: dict) -> bytes:
    """Encode the status summary payload.
    编码状态摘要载荷。
    """
    return _encode(d)


def encode_scan(networks: list) -> bytes:
    """Encode a Wi-Fi scan result list.
    编码 Wi-Fi 扫描结果列表。
    """
    return _encode({'networks': networks})


def encode_result(d: dict) -> bytes:
    """Encode a provisioning result payload.
    编码配网结果载荷。
    """
    return _encode(d)


def parse_config(raw: bytes) -> dict:
    """Parse a Wi-Fi config payload and require a JSON object.
    解析 Wi-Fi 配置载荷并要求为 JSON object。
    """
    try:
        decoded = raw.decode('utf-8')
        value = json.loads(decoded)
    except (UnicodeDecodeError, json.JSONDecodeError, TypeError) as exc:
        raise InvalidJson('invalid json') from exc
    if not isinstance(value, dict):
        raise InvalidJson('config must be a json object')
    return value


def sort_scan(entries: list[dict], limit: int = 15) -> list[dict]:
    """Sort scan entries by signal strength descending and truncate.
    按信号强度降序排序并截断扫描项。
    """

    def _signal(entry: dict) -> int:
        try:
            return int(entry.get('signal', 0) or 0)
        except (TypeError, ValueError):
            return 0

    ordered = sorted(entries, key=_signal, reverse=True)
    return ordered[:max(0, int(limit))]


def advertise_name(hostname: str, header: str = DEFAULT_NAME_PREFIX, max_bytes: int = 24) -> str:
    """Build a UTF-8 safe advertising name no longer than ``max_bytes``.
    构建不超过 ``max_bytes`` 的 UTF-8 安全广播名。
    """
    name = f"{header}{hostname or ''}"
    encoded = name.encode('utf-8')
    if len(encoded) <= max_bytes:
        return name
    clipped = bytearray()
    for char in name:
        piece = char.encode('utf-8')
        if len(clipped) + len(piece) > max_bytes:
            break
        clipped.extend(piece)
    return clipped.decode('utf-8')
