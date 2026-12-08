"""Assemble the provisioning daemon and verify administrator tokens.
组装配网守护进程并校验管理员令牌。
"""

from __future__ import annotations

import logging
import secrets
import signal
import threading

from iir_common.auth import admin_token_from_env

from .gatt import GattServer, available
from .protocol import CHAR_PROV_RESULT_UUID, encode_result
from .settings import Settings
from .state import Provisioner

_LOGGER = logging.getLogger(__name__)


def verify_token(token: str) -> bool:
    """Constant-time token check against the shared admin-token source.

    Fails closed when the token is missing, empty, or not configured; the raw
    token is never logged.
    对共享管理员令牌源做常量时间比较。令牌缺失、为空或未配置时失败关闭；
    原始令牌绝不落日志。
    """
    expected = admin_token_from_env()
    if not expected or not token or not isinstance(token, str):
        return False
    try:
        return secrets.compare_digest(token.encode('utf-8'), expected.encode('utf-8'))
    except (UnicodeError, AttributeError):
        return False


def main() -> int:
    """Start the BLE GATT server and block until SIGINT/SIGTERM.
    启动 BLE GATT 服务并阻塞直到 SIGINT/SIGTERM。
    """
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s %(levelname)s %(name)s: %(message)s',
    )
    settings = Settings.from_env()
    if not available():
        _LOGGER.error('BLE GATT unavailable: dbus-next or BlueZ is not present')
        return 1

    server: GattServer | None = None

    def _on_change(snapshot: dict) -> None:
        if server is not None:
            server.notify(CHAR_PROV_RESULT_UUID, encode_result(snapshot))

    provisioner = Provisioner(str(settings.prefs_path), on_change=_on_change)
    server = GattServer(settings, provisioner, verify_token)
    try:
        server.start()
    # Startup failure is a clean non-zero exit; no exception reaches the caller.
    # 启动失败以非零码干净退出，异常不外抛。
    except Exception:  # noqa: BLE001
        _LOGGER.exception('failed to start BLE GATT server')
        server.stop()
        return 1

    stop_event = threading.Event()

    def _handle_signal(signum, frame) -> None:
        _LOGGER.info('received signal %s, stopping', signum)
        stop_event.set()

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)
    _LOGGER.info('BLE provisioning daemon running')
    try:
        stop_event.wait()
    finally:
        server.stop()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())