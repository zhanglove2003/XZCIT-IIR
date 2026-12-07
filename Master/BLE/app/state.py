"""Provisioning state machine with asynchronous connect and notifications.
带异步连接与通知的配网状态机。

The state lock only protects in-memory fields; ``nmcli`` and file I/O always
run outside the lock so notifications are never blocked by a slow command.
状态锁仅保护内存字段；``nmcli`` 与文件 IO 一律在锁外执行，避免慢命令阻塞通知。
"""

from __future__ import annotations

import logging
import threading

from .status import read_ipv4, read_prefs
from .wifi import connect_wifi, validate_config

_LOGGER = logging.getLogger(__name__)


class Provisioner:
    """Thread-safe ``idle -> connecting -> connected | failed`` machine.
    线程安全的 ``idle -> connecting -> connected | failed`` 状态机。
    """

    def __init__(self, prefs_path: str, connector=connect_wifi, on_change=None):
        self._prefs_path = str(prefs_path)
        self._connector = connector
        self._on_change = on_change
        self._lock = threading.Lock()
        self._state = 'idle'
        self._ipv4: str | None = None
        self._error: str | None = None

    def snapshot(self) -> dict:
        """Return a consistent snapshot, merging current preferences.
        返回一致的状态快照，并合并当前偏好。
        """
        prefs = read_prefs(self._prefs_path)
        with self._lock:
            state = self._state
            ipv4 = self._ipv4
            error = self._error
        return {
            'state': state,
            'ipv4': ipv4,
            'web_port': _prefs_port(prefs),
            'force_https': _prefs_force_https(prefs),
            'error': error,
        }

    def submit(self, cfg: dict) -> tuple[bool, str | None]:
        """Validate, mark ``connecting``, and connect in a background thread.
        校验后置为 ``connecting``，并在后台线程执行连接。
        """
        normalized, error = validate_config(cfg)
        if error is not None:
            return False, error
        with self._lock:
            if self._state == 'connecting':
                return False, 'busy'
            self._state = 'connecting'
            self._error = None
        self._publish()
        thread = threading.Thread(
            target=self._connect,
            args=(normalized,),
            name='ble-provisioner',
            daemon=True,
        )
        thread.start()
        return True, None

    def mark_failed(self, code: str) -> None:
        """Force the machine into ``failed`` for a rejected payload.
        因载荷被拒而强制进入 ``failed`` 状态。
        """
        with self._lock:
            self._state = 'failed'
            self._error = code
        self._publish()

    def _connect(self, cfg: dict) -> None:
        try:
            ok, error = self._connector(cfg)
        # Any backend failure maps to ``failed`` without killing the daemon.
        # 任何后端异常都映射为 ``failed``，不拖垮守护进程。
        except Exception:  # noqa: BLE001
            _LOGGER.exception('wifi connector raised an unexpected error')
            ok, error = False, 'nmcli_failed'

        ipv4 = read_ipv4() if ok else None
        with self._lock:
            if ok:
                self._state = 'connected'
                self._ipv4 = ipv4
                self._error = None
            else:
                self._state = 'failed'
                self._error = error or 'nmcli_failed'
        self._publish()

    def _publish(self) -> None:
        callback = self._on_change
        if callback is None:
            return
        try:
            callback(self.snapshot())
        except Exception:  # noqa: BLE001 - notification must not kill the daemon
            _LOGGER.exception('provisioning change callback failed')


def _prefs_port(prefs: dict) -> int:
    try:
        port = int(prefs.get('web_port', 8443))
    except (TypeError, ValueError):
        return 8443
    return port if 1 <= port <= 65535 else 8443


def _prefs_force_https(prefs: dict) -> bool:
    value = prefs.get('force_https', True)
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() not in ('false', '0', 'no', 'off', '')
    return bool(value)