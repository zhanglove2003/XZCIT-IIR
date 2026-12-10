"""Runtime settings for the BLE provisioning daemon.
BLE 配网守护进程的运行时配置。
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

from iir_common.robot_preferences import DEFAULT_PREFS_PATH

from .protocol import DEFAULT_MAX_PAYLOAD, DEFAULT_NAME_PREFIX

DEFAULT_ADAPTER = 'hci0'


def _max_payload_from_env() -> int:
    try:
        value = int(os.environ.get('IIR_BLE_MAX_PAYLOAD', ''))
    except ValueError:
        return DEFAULT_MAX_PAYLOAD
    return value if value > 0 else DEFAULT_MAX_PAYLOAD


@dataclass
class Settings:
    """BLE daemon configuration resolved from ``IIR_BLE_*`` variables.
    由 ``IIR_BLE_*`` 环境变量解析的 BLE 守护进程配置。
    """

    adapter: str = DEFAULT_ADAPTER
    max_payload: int = DEFAULT_MAX_PAYLOAD
    name_prefix: str = DEFAULT_NAME_PREFIX
    fw_version: str = ''
    prefs_path: Path = Path(DEFAULT_PREFS_PATH)

    @classmethod
    def from_env(cls) -> 'Settings':
        """Build settings from the environment.
        从环境变量构建配置。
        """
        return cls(
            adapter=os.environ.get('IIR_BLE_ADAPTER', DEFAULT_ADAPTER).strip() or DEFAULT_ADAPTER,
            max_payload=_max_payload_from_env(),
            name_prefix=os.environ.get('IIR_BLE_NAME_PREFIX', DEFAULT_NAME_PREFIX),
            fw_version=os.environ.get('IIR_BLE_FW_VERSION', '').strip(),
            prefs_path=Path(os.environ.get('IIR_PREFS_FILE', DEFAULT_PREFS_PATH)).expanduser(),
        )
