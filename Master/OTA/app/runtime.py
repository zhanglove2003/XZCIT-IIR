"""Production OTA backends and running firmware verification.
生产 OTA 后端与运行固件版本验证。
"""

from __future__ import annotations

import os
import math
import subprocess
import time

from iir_common.ota_telemetry import is_fresh_age

from .backends import FlashError, HostUpdater, ModelUpdater
from .stm32_flasher import Stm32Flasher
from .telemetry import TelemetryError


class VersionVerificationError(RuntimeError):
    """Firmware runtime version could not be verified.
    无法验证固件运行版本。
    """


def _systemctl_cmd(scope: str, action: str, unit: str) -> list[str]:
    """Build a system or user systemctl command.
    构建系统级或用户级 systemctl 控制命令。
    """
    if str(scope).strip().lower() == 'user':
        return ['systemctl', '--user', action, unit]
    return ['systemctl', action, unit]


class StoppedChassisFlasher:
    """Stop the serial bridge before flashing.
    刷写前停止串口桥。
    """

    def __init__(self, flasher, command_runner, *,
                 chassis_service: str = 'iir-chassis.service',
                 chassis_scope: str = 'user'):
        self.flasher = flasher
        self.command_runner = command_runner
        self.chassis_service = chassis_service
        self.chassis_scope = chassis_scope

    def flash(self, firmware, *, version, progress):
        try:
            result = self.command_runner(_systemctl_cmd(self.chassis_scope, 'stop', self.chassis_service),
                                         capture_output=True, text=True, timeout=15, check=False)
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise FlashError(f'chassis stop failed: {exc}') from exc
        if result.returncode != 0:
            raise FlashError(f'chassis stop failed: {result.stderr or result.stdout}')
        return self.flasher.flash(firmware, version=version, progress=progress)


def build_backends(settings, *, command_runner=subprocess.run):
    """Create production flashing and release update backends.
    创建生产刷写与发布更新后端。
    """
    chassis_service = getattr(settings, 'chassis_service', 'iir-chassis.service')
    chassis_scope = getattr(settings, 'chassis_scope', 'user')
    flash_cmd_device = getattr(settings, 'flash_cmd_device', '/dev/iir_chassis')
    host_restart_unit = getattr(settings, 'host_restart_unit', 'iir.target')
    flasher = StoppedChassisFlasher(
        Stm32Flasher(device=settings.flash_device,
                     cmd_device=flash_cmd_device,
                     init_seq=settings.flash_init_seq,
                     exit_seq=settings.flash_exit_seq,
                     command_runner=command_runner),
        command_runner,
        chassis_service=chassis_service,
        chassis_scope=chassis_scope)

    def run(command, *, env=None):
        try:
            result = command_runner(command, capture_output=True, text=True, timeout=30,
                                    check=False, env=env)
        except (OSError, subprocess.TimeoutExpired):
            return False
        return result.returncode == 0

    def restart():
        return run(['systemctl', '--user', 'restart', host_restart_unit])

    def health():
        deploy = settings.root / 'current' / 'deploy'
        env = dict(os.environ, IIR_DEPLOY_DIR=str(deploy))
        return run([str(deploy / 'health.sh')], env=env)

    def restart_vision():
        return run(['systemctl', '--user', 'restart', 'iir-vision-rknn.service'])

    def vision_health():
        return run(['systemctl', '--user', 'is-active', '--quiet',
                    'iir-vision-rknn.service'])

    return (flasher,
            HostUpdater(settings.root, restart=restart, health_check=health),
            ModelUpdater(settings.root, restart=restart_vision,
                         health_check=vision_health))


def build_version_verifier(settings, state_reader, *, start=None, clock=time.time,
                           monotonic=time.monotonic, sleep=time.sleep,
                           command_runner=subprocess.run):
    """Start the bridge and validate a fresh post-flash runtime version.
    启动串口桥并验证刷写后的新鲜运行版本。
    """
    chassis_service = getattr(settings, 'chassis_service', 'iir-chassis.service')
    chassis_scope = getattr(settings, 'chassis_scope', 'user')

    def default_start():
        try:
            result = command_runner(_systemctl_cmd(chassis_scope, 'start', chassis_service),
                                    capture_output=True, text=True, timeout=15, check=False)
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise VersionVerificationError(f'chassis start failed: {exc}') from exc
        if result.returncode != 0:
            raise VersionVerificationError(f'chassis start failed: {result.stderr or result.stdout}')

    start_bridge = start or default_start

    def verify(expected, after):
        deadline = monotonic() + 15.0
        start_bridge()
        while monotonic() < deadline:
            try:
                snapshot = state_reader.raw_snapshot()
                if monotonic() >= deadline:
                    break
                timestamp = snapshot['fw_version_timestamp']
                if isinstance(timestamp, bool) or not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp):
                    raise ValueError('invalid firmware timestamp')
                version = snapshot['fw_version']
                now = clock()
                if after < timestamp and is_fresh_age(now - timestamp):
                    if version != expected:
                        raise VersionVerificationError(f'firmware version mismatch: expected {expected}, got {version}')
                    return version
            except (KeyError, TypeError, ValueError, OSError, TelemetryError):
                pass
            sleep(0.1)
        raise VersionVerificationError(f'firmware version verification timeout: expected {expected}')

    return verify
