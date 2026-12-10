"""Best-effort device status collection for the BLE status characteristic.
为 BLE 状态特征提供尽力而为的设备状态采集。

Every collector degrades to ``None`` or a documented default; a single failed
source must never crash the daemon.
所有采集器失败时回退到 ``None`` 或文档化默认值；单个数据源失败绝不拖垮守护进程。
"""

from __future__ import annotations

import glob
import os

from .protocol import BLE_PROTO_VER

_DEFAULT_WEB_PORT = 8443
_DEFAULT_FORCE_HTTPS = True


def _prefs_port(prefs: dict) -> int:
    try:
        port = int(prefs.get('web_port', _DEFAULT_WEB_PORT))
    except (TypeError, ValueError, OverflowError):
        return _DEFAULT_WEB_PORT
    return port if 1 <= port <= 65535 else _DEFAULT_WEB_PORT


def _prefs_force_https(prefs: dict) -> bool:
    value = prefs.get('force_https', _DEFAULT_FORCE_HTTPS)
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() not in ('false', '0', 'no', 'off', '')
    return bool(value)


def web_endpoint_fields(prefs: dict) -> dict[str, int | bool]:
    """Normalize the connection fields shared by both BLE payloads.
    归一化两种 BLE 载荷共用的连接字段。
    """
    return {
        'web_port': _prefs_port(prefs),
        'force_https': _prefs_force_https(prefs),
    }


def read_battery() -> tuple[float | None, int | None]:
    """Read battery voltage (V) and capacity (%), falling back to ``(None, None)``.
    读取电池电压（V）与电量（%），失败时回退 ``(None, None)``。
    """
    voltage: float | None = None
    capacity: int | None = None
    for root in sorted(glob.glob('/sys/class/power_supply/*')):
        if voltage is None:
            try:
                with open(os.path.join(root, 'voltage_now'), 'r', encoding='ascii') as handle:
                    voltage = round(int(handle.read().strip()) / 1_000_000.0, 2)
            except (OSError, ValueError):
                pass
        if capacity is None:
            try:
                with open(os.path.join(root, 'capacity'), 'r', encoding='ascii') as handle:
                    capacity = int(handle.read().strip())
            except (OSError, ValueError):
                pass
        if voltage is not None and capacity is not None:
            break
    return voltage, capacity


def _str_or_none(value) -> str | None:
    if value is None:
        return None
    text = str(value)
    return text or None


def build_status(
    hostname: str,
    wifi_ssid: str | None,
    ipv4: str | None,
    prefs: dict,
    battery: tuple[float | None, int | None],
    fw_version: str,
) -> dict:
    """Build the JSON status summary served on ``CHAR_STATUS``.
    构建 ``CHAR_STATUS`` 返回的 JSON 状态摘要。
    """
    voltage, capacity = battery if battery else (None, None)
    return {
        'hostname': hostname,
        'wifi_ssid': _str_or_none(wifi_ssid),
        'ipv4': _str_or_none(ipv4),
        **web_endpoint_fields(prefs or {}),
        'battery_v': voltage,
        'battery_pct': capacity,
        'fw_version': fw_version or '',
        'ble_proto_ver': BLE_PROTO_VER,
    }
