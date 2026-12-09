"""Deterministic OTA test backends.
确定性 OTA 测试后端。
"""

from pathlib import Path
from typing import Callable

from OTA.app.backends import FlashError, FlashResult


class MockFlasherBackend:
    """Deterministic flasher used by OTA unit tests.
    OTA 单元测试使用的确定性刷写后端。
    """

    def __init__(self, *, fail_at: str | None = None):
        self.fail_at = fail_at
        self.calls: list[dict] = []

    def flash(self, firmware: Path, *, version: str,
              progress: Callable[[int, str], None]) -> FlashResult:
        """Simulate BACKUP/FLASHING/VERIFYING stages.
        模拟 BACKUP/FLASHING/VERIFYING 阶段。
        """
        self.calls.append({'firmware': str(firmware), 'version': version})
        for percent, stage in ((10, 'BACKUP'), (40, 'FLASHING'), (80, 'VERIFYING')):
            if self.fail_at == stage:
                raise FlashError(f'injected failure at {stage}')
            progress(percent, stage)
        progress(100, 'DONE')
        return FlashResult(True, version=version, message='mock flash complete')


class MockHostUpdater:
    """Deterministic host updater used by OTA unit tests.
    OTA 单元测试使用的确定性主机更新后端。
    """

    def __init__(self, *, health_ok: bool = True):
        self.health_ok = health_ok
        self.calls: list[str] = []

    def apply(self, artifact: Path, *, version: str = '',
              expected_sha256: str | None = None,
              restart: bool = True) -> dict:
        """Record a host update without touching /opt/iir.
        记录一次主机更新，不触碰 /opt/iir。
        """
        self.calls.append(str(artifact))
        return {'success': self.health_ok,
                'version': version or Path(artifact).name}

    def rollback(self) -> dict:
        """Record a host rollback request.
        记录一次主机回滚请求。
        """
        self.calls.append('rollback')
        return {'success': True}


class MockModelUpdater:
    """Deterministic model updater used by OTA unit tests.
    OTA 单元测试使用的确定性模型更新后端。
    """

    def __init__(self, *, load_ok: bool = True):
        self.load_ok = load_ok
        self.calls: list[str] = []

    def apply(self, artifact: Path, *, version: str = '',
              expected_sha256: str | None = None,
              labels_file: Path | None = None) -> dict:
        """Record a model hot-update without restarting services.
        记录一次模型热更新，不重启服务。
        """
        self.calls.append(str(artifact))
        return {'success': self.load_ok,
                'version': version or Path(artifact).name}

    def rollback(self) -> dict:
        """Record a model rollback request.
        记录一次模型回滚请求。
        """
        self.calls.append('rollback')
        return {'success': True}
