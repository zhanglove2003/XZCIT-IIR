"""Runtime settings for the BLE provisioning daemon.
BLE 配网守护进程的运行时配置。
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

from iir_common.robot_preferences import DEFAULT_PREFS_PATH


def _env_int(name: str, default: int, minimum: int = 0) -> int:
    raw = os.environ.get(name, '').strip()
    if not raw:
        return default
    try:
        value = int(raw)
    except ValueError:
        return default
    return value if value >= minimum else default


@dataclass
class Settings:
    """BLE daemon configuration resolved from ``IIR_BLE_*`` variables.
    由 ``IIR_BLE_*`` 环境变量解析的 BLE 守护进程配置。
    """

    adapter: str = 'hci0'
    nmcli_bin: str = 'nmcli'
    max_payload: int = 2048
    proto_ver: int = 1
    name_prefix: str = 'XZCIT-IIR-'
    fw_version: str = ''
    band: str = 'bg'
    connect_timeout: float = 30.0
    prefs_path: Path = Path(DEFAULT_PREFS_PATH)

    @classmethod
    def from_env(cls) -> 'Settings':
        """Build settings from the environment.
        从环境变量构建配置。
        """
        return cls(
            adapter=os.environ.get('IIR_BLE_ADAPTER', 'hci0').strip() or 'hci0',
            nmcli_bin=os.environ.get('IIR_BLE_NMCLI_BIN', 'nmcli').strip() or 'nmcli',
            max_payload=_env_int('IIR_BLE_MAX_PAYLOAD', 2048, minimum=1),
            proto_ver=_env_int('IIR_BLE_PROTO_VER', 1, minimum=1),
            name_prefix=os.environ.get('IIR_BLE_NAME_PREFIX', 'XZCIT-IIR-'),
            fw_version=os.environ.get('IIR_BLE_FW_VERSION', '').strip(),
            band=os.environ.get('IIR_BLE_BAND', 'bg').strip() or 'bg',
            connect_timeout=float(_env_int('IIR_BLE_CONNECT_TIMEOUT', 30, minimum=1)),
            prefs_path=Path(os.environ.get('IIR_PREFS_FILE', DEFAULT_PREFS_PATH)).expanduser(),
        )
