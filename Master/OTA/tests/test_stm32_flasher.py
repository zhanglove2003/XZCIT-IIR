"""Tests for the dual-channel stm32flash wrapper (soft CMD_ENTER_ISP + DTR/RTS fallback).
使用双通道（软复位 CMD_ENTER_ISP 优先 + 硬件 DTR/RTS 回退）的 stm32flash 包装测试。
"""

import os
import pty
import select
import threading
import time
import tty
from pathlib import Path

import pytest

from OTA.app.backends import FlashError
from OTA.app.settings import Settings
from OTA.app.stm32_flasher import (
    Stm32Flasher,
    build_enter_isp_frame,
    extract_enter_isp_ack,
    extract_session_frame,
)


class _Completed:
    def __init__(self, returncode=0, stdout='', stderr=''):
        self.returncode = returncode
        self.stdout = stdout
        self.stderr = stderr


def _bcc(data: bytes) -> int:
    val = 0
    for byte in data:
        val ^= byte
    return val


def _build_session_frame(session_id: int = 0x12345678) -> bytes:
    buf = bytearray([0x7B, 0x7F, 0x01, 0x03]) + session_id.to_bytes(4, 'big') + bytearray([0x00, 0x00, 0x7D])
    buf[9] = _bcc(buf[:9])
    return bytes(buf)


def _build_isp_ack(accepted: bool, reason: int = 0) -> bytes:
    buf = bytearray([0x7C, 0x07, 0x03, 1 if accepted else 0, reason, 0, 0, 0, 0, 0, 0x7E])
    buf[9] = _bcc(buf[:9])
    return bytes(buf)


def test_stm32_flasher_builds_expected_command(tmp_path):
    """Build a command containing the ROM ISP sequence and verify reset on fallback.
    在回退路径下构建包含 ROM ISP 时序与校验复位的命令。
    """
    firmware = tmp_path / 'firmware.bin'
    firmware.write_bytes(b'fw')
    calls = []

    def runner(args, **kwargs):
        calls.append((args, kwargs))
        return _Completed()

    flasher = Stm32Flasher(device='/dev/iir_chassis', cmd_device='/dev/nonexistent_chassis',
                           init_seq='rts,-dtr,dtr', exit_seq='-rts,-dtr,dtr',
                           command_runner=runner)
    result = flasher.flash(firmware, version='1.2.0', progress=lambda *_: None)
    assert result.success
    command = calls[0][0]
    assert '-w' in command and str(firmware) in command
    assert command[-1] == '/dev/iir_chassis'
    assert '-i' in command


def test_stm32_flasher_reports_failure(tmp_path):
    """Propagate stm32flash non-zero exit code as FlashError.
    将 stm32flash 非零退出码传播为 FlashError。
    """
    firmware = tmp_path / 'firmware.bin'
    firmware.write_bytes(b'fw')
    flasher = Stm32Flasher(cmd_device='/dev/nonexistent_chassis',
                           command_runner=lambda *a, **k: _Completed(returncode=2, stderr='bad'))
    with pytest.raises(FlashError, match='bad'):
        flasher.flash(firmware, version='1.2.0', progress=lambda *_: None)


def test_command_uses_one_combined_sequence_and_go():
    flasher = Stm32Flasher(init_seq='rts,-dtr,dtr,,', exit_seq='-rts,-dtr,dtr')
    command = flasher.command(Path('fw.bin'))
    assert command.count('-i') == 1
    assert command[command.index('-i') + 1] == 'rts,-dtr,dtr,,:-rts,-dtr,dtr'
    assert command[command.index('-g') + 1] == '0x08000000'
    assert command[-1] == '/dev/iir_chassis'
    assert flasher.cmd_device == '/dev/iir_chassis'


def test_settings_serial_defaults_and_env_overrides(monkeypatch):
    """Settings default both command and flash ports to /dev/iir_chassis and support dual-port overrides.
    验证配置默认将命令口与烧录口均指向 /dev/iir_chassis，并支持独立环境变量覆盖双串口接线。
    """
    monkeypatch.delenv('IIR_OTA_CHASSIS_DEVICE', raising=False)
    monkeypatch.delenv('STM32FLASH_DEVICE', raising=False)
    default_cfg = Settings.from_env()
    assert default_cfg.flash_cmd_device == '/dev/iir_chassis'
    assert default_cfg.flash_device == '/dev/iir_chassis'

    monkeypatch.setenv('IIR_OTA_CHASSIS_DEVICE', '/dev/ttyACM0')
    single_override = Settings.from_env()
    assert single_override.flash_cmd_device == '/dev/ttyACM0'
    assert single_override.flash_device == '/dev/ttyACM0'

    monkeypatch.setenv('STM32FLASH_DEVICE', '/dev/iir_chassis_isp')
    dual_override = Settings.from_env()
    assert dual_override.flash_cmd_device == '/dev/ttyACM0'
    assert dual_override.flash_device == '/dev/iir_chassis_isp'


def test_command_omits_gpio_sequence_for_soft_isp():
    command = Stm32Flasher(device='/dev/iir_chassis_isp').command(Path('fw.bin'), use_gpio_seq=False)
    assert '-i' not in command
    assert command == ['stm32flash', '-b', '115200', '-w', 'fw.bin', '-v', '-g', '0x08000000', '/dev/iir_chassis_isp']


def test_command_rejects_duplicate_exit_sequence():
    with pytest.raises(FlashError):
        Stm32Flasher(init_seq='entry:exit', exit_seq='exit').command(Path('fw.bin'))


def test_flash_reports_no_unperformed_backup_or_completion(tmp_path):
    firmware = tmp_path / 'fw.bin'
    firmware.write_bytes(b'fw')
    stages = []
    Stm32Flasher(cmd_device='/dev/nonexistent_chassis',
                 command_runner=lambda *args, **kwargs: _Completed()).flash(
        firmware, version='1.0.0', progress=lambda percent, stage: stages.append(stage))
    assert 'BACKUP' not in stages
    assert 'DONE' not in stages


def test_soft_isp_primary_channel_omits_gpio_seq_and_delays(tmp_path):
    """When CMD_ENTER_ISP succeeds over PTY, delay 200 ms and call stm32flash without -i.
    当串口软复位 CMD_ENTER_ISP 返回接受 ACK 时，延时 200 ms 并免 -i 调用 stm32flash。
    """
    firmware = tmp_path / 'fw.bin'
    firmware.write_bytes(b'fw')
    master_fd, slave_fd = pty.openpty()
    tty.setraw(slave_fd)
    slave_path = os.ttyname(slave_fd)
    seen = {}

    def fake_mcu():
        try:
            buf = bytearray()
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                os.write(master_fd, _build_session_frame())
                r, _, _ = select.select([master_fd], [], [], 0.03)
                if r:
                    buf.extend(os.read(master_fd, 256))
                    if build_enter_isp_frame() in buf:
                        break
            seen['rx'] = bytes(buf)
            os.write(master_fd, _build_isp_ack(True))
        except OSError:
            pass

    thread = threading.Thread(target=fake_mcu, daemon=True)
    thread.start()
    calls = []
    sleeps = []

    try:
        flasher = Stm32Flasher(
            device='/dev/iir_chassis_isp',
            cmd_device=slave_path,
            init_seq='rts,-dtr,dtr,,',
            exit_seq='-rts,-dtr,dtr',
            isp_ack_timeout_s=1.5,
            command_runner=lambda args, **kwargs: calls.append(args) or _Completed(),
            sleep=sleeps.append,
        )
        result = flasher.flash(firmware, version='1.0.4', progress=lambda *_: None)
    finally:
        thread.join(timeout=1.0)
        os.close(master_fd)
        os.close(slave_fd)

    assert result.success is True
    assert sleeps == [0.2]
    assert len(calls) == 1
    assert '-i' not in calls[0]
    assert calls[0][:3] == ['stm32flash', '-b', '115200']
    assert extract_session_frame(seen['rx']) == _build_session_frame()
    assert build_enter_isp_frame() in seen['rx']


def test_soft_isp_safety_rejection_blocks_hardware_fallback(tmp_path):
    """Explicit safety rejection ACK from chassis must fail without DTR/RTS fallback.
    底盘明确返回安全拒绝 ACK 时必须立即报错，严禁回退硬件 DTR/RTS 强制复位。
    """
    firmware = tmp_path / 'fw.bin'
    firmware.write_bytes(b'fw')
    master_fd, slave_fd = pty.openpty()
    tty.setraw(slave_fd)
    slave_path = os.ttyname(slave_fd)

    def fake_mcu():
        try:
            buf = bytearray()
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                os.write(master_fd, _build_session_frame())
                r, _, _ = select.select([master_fd], [], [], 0.03)
                if r:
                    buf.extend(os.read(master_fd, 256))
                    if build_enter_isp_frame() in buf:
                        break
            os.write(master_fd, _build_isp_ack(False, reason=0x08))
        except OSError:
            pass

    thread = threading.Thread(target=fake_mcu, daemon=True)
    thread.start()
    calls = []

    try:
        flasher = Stm32Flasher(
            device='/dev/iir_chassis_isp',
            cmd_device=slave_path,
            init_seq='rts,-dtr,dtr,,',
            isp_ack_timeout_s=1.5,
            command_runner=lambda args, **kwargs: calls.append(args) or _Completed(),
        )
        with pytest.raises(FlashError, match='rejected CMD_ENTER_ISP'):
            flasher.flash(firmware, version='1.0.4', progress=lambda *_: None)
    finally:
        thread.join(timeout=1.0)
        os.close(master_fd)
        os.close(slave_fd)

    assert calls == []


def test_unresponsive_app_falls_back_to_hardware_gpio_sequence(tmp_path):
    """When App does not respond on cmd_device, automatically fall back to -i recovery.
    当 App 无响应（例如已变砖）时，自动回退到配置的硬件 DTR/RTS -i 时序救砖。
    """
    firmware = tmp_path / 'fw.bin'
    firmware.write_bytes(b'fw')
    master_fd, slave_fd = pty.openpty()
    slave_path = os.ttyname(slave_fd)
    calls = []
    sleeps = []

    try:
        flasher = Stm32Flasher(
            device='/dev/iir_chassis_isp',
            cmd_device=slave_path,
            init_seq='rts,-dtr,dtr,,',
            exit_seq='-rts,-dtr,dtr',
            isp_ack_timeout_s=0.15,
            command_runner=lambda args, **kwargs: calls.append(args) or _Completed(),
            sleep=sleeps.append,
        )
        result = flasher.flash(firmware, version='1.0.4', progress=lambda *_: None)
    finally:
        os.close(master_fd)
        os.close(slave_fd)

    assert result.success is True
    assert sleeps == []
    assert len(calls) == 1
    assert '-i' in calls[0]
    assert calls[0][calls[0].index('-i') + 1] == 'rts,-dtr,dtr,,:-rts,-dtr,dtr'
    assert extract_enter_isp_ack(b'\x00' * 11) is None
