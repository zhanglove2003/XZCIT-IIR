import tarfile
from types import SimpleNamespace

import pytest

from OTA.app.backends import FlashError
from OTA.app.runtime import VersionVerificationError, build_backends, build_version_verifier
from OTA.app.settings import Settings
from OTA.app.stm32_flasher import Stm32Flasher
from OTA.app.telemetry import TelemetryError


def test_version_matches_fresh_post_flash_report():
    starts = []
    reader = SimpleNamespace(raw_snapshot=lambda: {'fw_version': '1.2.3', 'fw_version_timestamp': 101.0})
    verify = build_version_verifier(Settings(), reader, start=lambda: starts.append(True),
                                    clock=lambda: 101.5, monotonic=lambda: 0.0, sleep=lambda _: None)
    assert verify('1.2.3', 100.0) == '1.2.3'
    assert starts == [True]


def test_version_mismatch_fails():
    reader = SimpleNamespace(raw_snapshot=lambda: {'fw_version': '1.2.4', 'fw_version_timestamp': 101.0})
    verify = build_version_verifier(Settings(), reader, start=lambda: None,
                                    clock=lambda: 101.5, monotonic=lambda: 0.0, sleep=lambda _: None)
    with pytest.raises(VersionVerificationError, match='mismatch'):
        verify('1.2.3', 100.0)


def test_version_timeout_fails():
    times = iter([0.0, 16.0])
    reader = SimpleNamespace(raw_snapshot=lambda: {})
    verify = build_version_verifier(Settings(), reader, start=lambda: None,
                                    clock=lambda: 101.0, monotonic=lambda: next(times), sleep=lambda _: None)
    with pytest.raises(VersionVerificationError, match='timeout'):
        verify('1.2.3', 100.0)


@pytest.mark.parametrize('now,after,fresh', [
    (101.0, 100.0, True), (103.0, 100.0, True), (103.001, 100.0, False),
    (100.999, 100.0, False), (101.0, 101.0, False),
])
def test_firmware_report_must_be_fresh_and_strictly_after_flash(now, after, fresh):
    times = iter([0, 1, 1, 16])
    reader = SimpleNamespace(raw_snapshot=lambda: {'fw_version': '1.2.3', 'fw_version_timestamp': 101.0})
    verify = build_version_verifier(Settings(), reader, start=lambda: None,
                                    clock=lambda: now, monotonic=lambda: next(times), sleep=lambda _: None)
    if fresh:
        assert verify('1.2.3', after) == '1.2.3'
    else:
        with pytest.raises(VersionVerificationError, match='timeout'):
            verify('1.2.3', after)


def test_flash_is_blocked_when_chassis_stop_fails(tmp_path):
    settings = Settings(root=tmp_path, flash_device='/dev/iir_chassis_isp')
    def runner(*args, **kwargs):
        return SimpleNamespace(returncode=1, stderr='stop failed', stdout='')
    flasher, _, _ = build_backends(settings, command_runner=runner)
    with pytest.raises(FlashError, match='stop failed'):
        flasher.flash(tmp_path / 'fw.bin', version='1.0.0', progress=lambda *_: None)


def test_version_waits_after_telemetry_failure():
    readings = iter([TelemetryError('503'), {'fw_version': '1.2.3', 'fw_version_timestamp': 101.0}])
    def read():
        result = next(readings)
        if isinstance(result, Exception):
            raise result
        return result
    verify = build_version_verifier(Settings(), SimpleNamespace(raw_snapshot=read),
                                    start=lambda: None, clock=lambda: 101.5,
                                    monotonic=lambda: 0, sleep=lambda _: None)
    assert verify('1.2.3', 100) == '1.2.3'


@pytest.mark.parametrize('timestamp', [True, float('nan'), float('inf')])
def test_invalid_timestamp_cannot_verify(timestamp):
    times = iter([0, 1, 16])
    reader = SimpleNamespace(raw_snapshot=lambda: {'fw_version': '1.2.3', 'fw_version_timestamp': timestamp})
    verify = build_version_verifier(Settings(), reader, start=lambda: None,
                                    clock=lambda: 1, monotonic=lambda: next(times), sleep=lambda _: None)
    with pytest.raises(VersionVerificationError, match='timeout'):
        verify('1.2.3', 0)


def test_start_time_counts_toward_version_deadline():
    now = [0]
    def start():
        now[0] = 16
    reader = SimpleNamespace(raw_snapshot=lambda: pytest.fail('deadline already expired'))
    verify = build_version_verifier(Settings(), reader, start=start,
                                    monotonic=lambda: now[0], sleep=lambda _: None)
    with pytest.raises(VersionVerificationError, match='timeout'):
        verify('1.2.3', 0)


def test_late_matching_response_cannot_verify():
    times = iter([0, 1, 16])
    reader = SimpleNamespace(raw_snapshot=lambda: {'fw_version': '1.2.3', 'fw_version_timestamp': 101})
    verify = build_version_verifier(Settings(), reader, start=lambda: None,
                                    clock=lambda: 101.5, monotonic=lambda: next(times), sleep=lambda _: None)
    with pytest.raises(VersionVerificationError, match='timeout'):
        verify('1.2.3', 100)


def test_directory_artifacts_are_rejected_by_file_installers(tmp_path):
    settings = Settings(root=tmp_path)
    _, host, model = build_backends(settings)
    for backend, dirname in ((host, 'release-dir'), (model, 'model-dir')):
        directory = tmp_path / dirname
        directory.mkdir()
        with pytest.raises(ValueError, match='not a directory'):
            backend.apply(directory, version='1.2.0')


@pytest.mark.parametrize('scope,scope_flag', [('user', ['--user']), ('system', [])])
def test_chassis_scope_and_host_restart_unit_from_settings(tmp_path, monkeypatch, scope, scope_flag):
    commands = []
    command_devices = []

    def runner(cmd, **_kwargs):
        commands.append(cmd)
        return SimpleNamespace(returncode=0, stdout='', stderr='')

    def request_isp(flasher):
        command_devices.append(flasher.cmd_device)
        return False

    monkeypatch.setattr(Stm32Flasher, '_request_enter_isp_serial', request_isp)
    settings = Settings(
        root=tmp_path,
        flash_device=str(tmp_path / 'flash-port'),
        flash_cmd_device=str(tmp_path / 'command-port'),
        flash_init_seq='rts,-dtr,dtr,,',
        chassis_service='iir-stage4-readonly.service',
        chassis_scope=scope,
        host_restart_unit='iir-gateway.service',
    )
    fw = tmp_path / 'fw.bin'
    fw.write_bytes(b'fw')
    flasher, host, _ = build_backends(settings, command_runner=runner)
    flasher.flash(fw, version='1.0.2', progress=lambda *_: None)
    assert commands[0] == ['systemctl', *scope_flag, 'stop', 'iir-stage4-readonly.service']
    assert command_devices == [settings.flash_cmd_device]
    assert commands[1][0] == 'stm32flash'
    assert commands[1][-1] == settings.flash_device

    reader = SimpleNamespace(raw_snapshot=lambda: {'fw_version': '1.0.2', 'fw_version_timestamp': 101.0})
    verify = build_version_verifier(settings, reader, clock=lambda: 101.5,
                                    monotonic=lambda: 0.0, sleep=lambda _: None,
                                    command_runner=runner)
    assert verify('1.0.2', 100.0) == '1.0.2'
    assert commands[2] == ['systemctl', *scope_flag, 'start', 'iir-stage4-readonly.service']

    archive = tmp_path / 'host.tar.gz'
    health = tmp_path / 'health.sh'
    health.write_text('#!/bin/sh\nexit 0\n', encoding='utf-8')
    with tarfile.open(archive, 'w:gz') as tar:
        tar.add(health, arcname='deploy/health.sh')
    result = host.apply(archive, version='1.0.2')
    assert result['success'] is True
    assert ['systemctl', '--user', 'restart', 'iir-gateway.service'] in commands
