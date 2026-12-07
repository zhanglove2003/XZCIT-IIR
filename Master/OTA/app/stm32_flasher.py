"""STM32 ST ROM ISP flashing backend using dual-channel entry and stm32flash.
使用软复位通道优先与硬件 DTR/RTS 兜底双通道的 STM32 ST ROM ISP 刷写后端。

Channel 1 (Primary): Send protocol_v3 ``CMD_ENTER_ISP`` over the runtime chassis
serial port after stopping ``iir-chassis.service``, wait for the firmware safety
ACK, sleep 200 ms for MCU reset into ST System Memory ROM, then invoke
``stm32flash -b 115200`` without ``-i``.
主通道：停止 ``iir-chassis.service`` 释放串口后，优先通过运行串口发送 protocol_v3
``CMD_ENTER_ISP`` 请求并等待安全确认 ACK，延时 200 ms 后免 ``-i`` 直接调用
``stm32flash -b 115200`` 校验并刷写。

Channel 2 (Recovery fallback): If the application does not respond (e.g. bricked
firmware), automatically fall back to the configured CH9102F hardware DTR/RTS
``-i`` sequence.
兜底通道：若底盘应用无响应（如已变砖），自动回退到配置的 CH9102F 硬件 DTR/RTS
``-i`` 时序进行救砖。
"""

from __future__ import annotations

import os
import select
import subprocess
import termios
import time
from pathlib import Path

from .backends import FlashError, FlashResult

_FRAME_HEADER = 0x7B
_FRAME_TAIL = 0x7D
_EXT_HEADER = 0x7C
_EXT_TAIL = 0x7E
_CMD_SESSION = 0x7F
_SESSION_SUB = 0x01
_PROTO_VERSION = 0x03
_CMD_ENTER_ISP = 0x07
_ISP_MAGIC = b'ISP1'  # 0x49535031


def _bcc(data: bytes | bytearray) -> int:
    """Compute 8-bit XOR block check character over data.
    计算字节序列的 8 位异或校验码（BCC）。
    """
    value = 0
    for byte in data:
        value ^= byte
    return value


def build_enter_isp_frame() -> bytes:
    """Build the 11-byte protocol_v3 CMD_ENTER_ISP request carrying magic 'ISP1'.
    构造携带防误触魔数 'ISP1' 的 11 字节 protocol_v3 CMD_ENTER_ISP 请求帧。
    """
    frame = bytearray(11)
    frame[0] = _FRAME_HEADER
    frame[1] = _CMD_ENTER_ISP
    frame[2] = _SESSION_SUB
    frame[3:7] = _ISP_MAGIC
    frame[7] = 0
    frame[8] = 0
    frame[9] = _bcc(frame[:9])
    frame[10] = _FRAME_TAIL
    return bytes(frame)


def extract_session_frame(buf: bytes | bytearray) -> bytes | None:
    """Return the first valid 11-byte v3 session advertisement frame in buf.
    从字节缓冲中提取首帧合法的 11 字节 v3 会话通告帧。
    """
    for idx in range(0, max(0, len(buf) - 10)):
        if buf[idx] != _FRAME_HEADER or buf[idx + 1] != _CMD_SESSION:
            continue
        cand = bytes(buf[idx:idx + 11])
        if (cand[2] == _SESSION_SUB and cand[3] == _PROTO_VERSION
                and cand[8] == 0 and cand[10] == _FRAME_TAIL
                and cand[9] == _bcc(cand[:9])):
            return cand
    return None


def extract_enter_isp_ack(buf: bytes | bytearray) -> tuple[bool, int] | None:
    """Return (accepted, reject_reason) if buf contains a valid CMD_ENTER_ISP ACK.
    若缓冲中包含合法的 CMD_ENTER_ISP 响应确认帧则返回 (accepted, reject_reason)。
    """
    for idx in range(0, max(0, len(buf) - 10)):
        if buf[idx] != _EXT_HEADER or buf[idx + 1] != _CMD_ENTER_ISP:
            continue
        cand = bytes(buf[idx:idx + 11])
        if (cand[2] == _PROTO_VERSION and cand[10] == _EXT_TAIL
                and cand[9] == _bcc(cand[:9]) and cand[3] in (0, 1)):
            return (cand[3] == 1, cand[4])
    return None


def _configure_raw_115200(fd: int) -> None:
    """Configure serial fd for 115200 8N1 raw mode with HUPCL cleared to prevent auto-reset.
    配置串口为 115200 8N1 原始模式并清除 HUPCL，防止关闭串口时误拉动控制线复位芯片。
    """
    attrs = termios.tcgetattr(fd)
    attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK
                  | termios.ISTRIP | termios.INLCR | termios.IGNCR
                  | termios.ICRNL | termios.IXON | termios.IXOFF)
    attrs[1] &= ~termios.OPOST
    attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB
                  | termios.HUPCL | termios.CRTSCTS)
    attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON
                  | termios.ISIG | termios.IEXTEN)
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


class Stm32Flasher:
    """Production wrapper around dual-channel soft ISP entry and ``stm32flash``.
    融合软复位进 ISP 主通道与 ``stm32flash`` 硬件救砖兜底通道的生产刷写封装。
    """

    def __init__(self, device: str = '/dev/iir_chassis', *,
                 cmd_device: str | None = None,
                 init_seq: str = '', exit_seq: str = '',
                 timeout_s: float = 120.0,
                 isp_ack_timeout_s: float = 2.0,
                 post_ack_delay_s: float = 0.2,
                 command_runner=subprocess.run,
                 isp_requester=None,
                 sleep=time.sleep):
        self.device = device
        # Default command port to the flashing port so single-cable /dev/iir_chassis works out of the box.
        # 命令口默认复用烧录口，确保单线 /dev/iir_chassis 接线开箱即用；双线时可单独传入 cmd_device。
        self.cmd_device = cmd_device if cmd_device is not None else device
        self.init_seq = init_seq
        self.exit_seq = exit_seq
        self.timeout_s = float(timeout_s)
        self.isp_ack_timeout_s = float(isp_ack_timeout_s)
        self.post_ack_delay_s = float(post_ack_delay_s)
        self.command_runner = command_runner
        self._isp_requester = isp_requester
        self.sleep = sleep

    def _gpio_sequence(self) -> str:
        """Build the combined CH9102F DTR/RTS GPIO sequence string.
        组装 CH9102F DTR/RTS 硬件时序参数字符串。
        """
        if self.exit_seq and ':' in self.init_seq:
            raise FlashError('exit sequence is already present in init sequence')
        sequence = self.init_seq
        if self.exit_seq:
            sequence += ':' + self.exit_seq
        return sequence

    def command(self, firmware: Path, *, use_gpio_seq: bool = True) -> list[str]:
        """Build the stm32flash write/verify/reset command.
        构建 stm32flash 写入/校验/复位命令（use_gpio_seq=False 时省略 -i 参数）。
        """
        args = ['stm32flash', '-b', '115200']
        if use_gpio_seq:
            sequence = self._gpio_sequence()
            if sequence:
                args += ['-i', sequence]
        args += ['-w', str(firmware), '-v', '-g', '0x08000000', self.device]
        return args

    def _request_enter_isp_serial(self) -> bool:
        """Send CMD_ENTER_ISP over cmd_device and wait for the chassis safety ACK.
        通过 cmd_device 串口下发 CMD_ENTER_ISP 并等待底盘安全确认 ACK。

        Returns True when accepted, False when the app is unreachable/unresponsive,
        and raises FlashError if the app explicitly rejected due to safety state.
        底盘接受返回 True；应用无响应/串口不可达返回 False 以便回退硬件救砖；
        若底盘明确因安全条件拒绝，则抛出 FlashError 阻断刷写。
        """
        try:
            fd = os.open(self.cmd_device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError:
            return False

        try:
            _configure_raw_115200(fd)
            termios.tcflush(fd, termios.TCIFLUSH)

            rx_buf = bytearray()
            session_deadline = time.monotonic() + min(1.25, max(0.2, self.isp_ack_timeout_s))
            sent_isp_cmd = False

            while time.monotonic() < session_deadline:
                remaining = max(0.01, session_deadline - time.monotonic())
                readable, _, _ = select.select([fd], [], [], min(0.05, remaining))
                if not readable:
                    continue
                try:
                    chunk = os.read(fd, 256)
                except BlockingIOError:
                    continue
                if not chunk:
                    continue
                rx_buf.extend(chunk)
                session_frame = extract_session_frame(rx_buf)
                if session_frame is not None:
                    os.write(fd, session_frame)
                    os.write(fd, build_enter_isp_frame())
                    sent_isp_cmd = True
                    rx_buf.clear()
                    break

            if not sent_isp_cmd:
                # Session may already be acknowledged prior to bridge stop; try once directly.
                # 若串口桥停止前已完成会话握手，直接尝试发送一次 CMD_ENTER_ISP。
                os.write(fd, build_enter_isp_frame())

            ack_deadline = time.monotonic() + self.isp_ack_timeout_s
            while time.monotonic() < ack_deadline:
                remaining = max(0.01, ack_deadline - time.monotonic())
                readable, _, _ = select.select([fd], [], [], min(0.05, remaining))
                if not readable:
                    continue
                try:
                    chunk = os.read(fd, 256)
                except BlockingIOError:
                    continue
                if not chunk:
                    continue
                rx_buf.extend(chunk)
                ack = extract_enter_isp_ack(rx_buf)
                if ack is not None:
                    accepted, reason = ack
                    if not accepted:
                        raise FlashError(
                            f'chassis rejected CMD_ENTER_ISP (reason=0x{reason:02x})'
                        )
                    return True
            return False
        except OSError:
            return False
        finally:
            try:
                os.close(fd)
            except OSError:
                pass

    def _run_stm32flash(self, firmware: Path, *, use_gpio_seq: bool):
        try:
            return self.command_runner(
                self.command(firmware, use_gpio_seq=use_gpio_seq),
                capture_output=True, text=True, timeout=self.timeout_s, check=False)
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise FlashError(f'stm32flash execution failed: {exc}') from exc

    def flash(self, firmware: Path, *, version: str,
              progress) -> FlashResult:
        """Flash firmware via soft CMD_ENTER_ISP first, falling back to hardware DTR/RTS -i.
        优先通过软复位 CMD_ENTER_ISP 通道刷写固件，App 无响应时自动回退硬件 DTR/RTS -i 救砖。
        """
        firmware = Path(firmware)
        if not firmware.is_file():
            raise FlashError(f'firmware not found: {firmware}')
        progress(5, 'FLASHING')

        requester = self._isp_requester if self._isp_requester is not None else self._request_enter_isp_serial
        soft_isp_entered = bool(requester())

        if soft_isp_entered:
            self.sleep(self.post_ack_delay_s)
            completed = self._run_stm32flash(firmware, use_gpio_seq=False)
            if completed.returncode == 0:
                progress(90, 'VERIFYING_VERSION')
                return FlashResult(
                    True, version=version,
                    message='stm32flash verified and reset (soft ISP)')
            # If soft-ISP flash failed and a hardware DTR/RTS sequence is configured, retry with -i.
            # 若免 -i 软复位通道刷写失败且配置了硬件时序，则自动回退到硬件 -i 时序救砖。
            if not self._gpio_sequence():
                raise FlashError(
                    (completed.stderr or completed.stdout or 'stm32flash failed').strip())

        completed = self._run_stm32flash(firmware, use_gpio_seq=True)
        if completed.returncode != 0:
            raise FlashError((completed.stderr or completed.stdout or 'stm32flash failed').strip())
        progress(90, 'VERIFYING_VERSION')
        return FlashResult(True, version=version, message='stm32flash verified and reset')


__all__ = [
    'Stm32Flasher',
    'build_enter_isp_frame',
    'extract_enter_isp_ack',
    'extract_session_frame',
]
