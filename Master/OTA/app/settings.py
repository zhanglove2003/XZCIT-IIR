"""Runtime settings for the independent OTA agent.
独立 OTA 代理的运行时配置。
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path


@dataclass
class Settings:
    """OTA agent process settings resolved from environment variables.
    由环境变量解析的 OTA 代理进程配置。
    """

    host: str = '127.0.0.1'
    port: int = 8090
    package_dir: Path = Path('/var/lib/iir-ota/packages')
    work_dir: Path = Path('/var/lib/iir-ota/work')
    firmware_version: str = '0.0.0'
    master_version: str = '0.0.0'
    model_version: str = '0.0.0'
    target_mcu: str = 'STM32F407VET6'
    chassis_type: str = 'DIFF'
    host_arch: str = 'aarch64'
    admin_token: str = ''
    password_sha256: str = ''
    telemetry_url: str = 'http://127.0.0.1:8089/internal/ota/state'
    root: Path = Path('/opt/iir')
    # Serial devices: single-cable Orange Pi wiring uses /dev/iir_chassis for both
    # CMD_ENTER_ISP (flash_cmd_device) and stm32flash (flash_device); dual-cable
    # CH9102F/USART1 setups can override STM32FLASH_DEVICE=/dev/iir_chassis_isp.
    # 串口设备配置：香橙派当前单线接线统一使用 /dev/iir_chassis 作为命令口与烧录口；
    # 若使用独立 CH9102F/USART1 双线接线，可通过 STM32FLASH_DEVICE 覆盖烧录口。
    flash_device: str = '/dev/iir_chassis'
    flash_cmd_device: str = '/dev/iir_chassis'
    flash_init_seq: str = 'rts,-dtr,dtr,,'
    flash_exit_seq: str = ''
    # Configurable systemd unit/scope and host restart unit for staged vs production setups.
    # 可配置底盘串口服务名/作用域及上位机重启目标单元，兼顾暂存验证与生产部署。
    chassis_service: str = 'iir-chassis.service'
    chassis_scope: str = 'user'
    host_restart_unit: str = 'iir.target'

    @classmethod
    def from_env(cls) -> 'Settings':
        """Build settings from ``IIR_OTA_*`` environment variables.
        从 ``IIR_OTA_*`` 环境变量构建配置。
        """
        scope = os.environ.get('IIR_OTA_CHASSIS_SCOPE', 'user').strip().lower()
        if scope not in ('system', 'user'):
            scope = 'user'
        flash_cmd_device = os.environ.get('IIR_OTA_CHASSIS_DEVICE', '').strip() or '/dev/iir_chassis'
        flash_device = os.environ.get('STM32FLASH_DEVICE', '').strip() or flash_cmd_device
        return cls(
            host=os.environ.get('IIR_OTA_HOST', '127.0.0.1'),
            port=int(os.environ.get('IIR_OTA_PORT', '8090')),
            package_dir=Path(os.environ.get('IIR_OTA_PACKAGE_DIR', '/var/lib/iir-ota/packages')).expanduser(),
            work_dir=Path(os.environ.get('IIR_OTA_WORK_DIR', '/var/lib/iir-ota/work')).expanduser(),
            firmware_version=os.environ.get('IIR_OTA_FW_VERSION', '0.0.0'),
            master_version=os.environ.get('IIR_OTA_MASTER_VERSION', '0.0.0'),
            model_version=os.environ.get('IIR_OTA_MODEL_VERSION', '0.0.0'),
            target_mcu=os.environ.get('IIR_OTA_TARGET_MCU', 'STM32F407VET6'),
            chassis_type=os.environ.get('IIR_OTA_CHASSIS_TYPE', 'DIFF'),
            host_arch=os.environ.get('IIR_OTA_HOST_ARCH', 'aarch64'),
            admin_token=(
                os.environ.get('IIR_ADMIN_TOKEN', '').strip()
                or os.environ.get('IIR_OTA_ADMIN_TOKEN', '').strip()
            ),
            password_sha256=os.environ.get('OPI_WEB_PASSWORD_SHA256', ''),
            telemetry_url=os.environ.get('IIR_OTA_TELEMETRY_URL', 'http://127.0.0.1:8089/internal/ota/state'),
            root=Path(os.environ.get('IIR_OTA_ROOT', '/opt/iir')),
            flash_device=flash_device,
            flash_cmd_device=flash_cmd_device,
            flash_init_seq=os.environ.get('STM32FLASH_INIT_SEQ', 'rts,-dtr,dtr,,'),
            flash_exit_seq=os.environ.get('STM32FLASH_EXIT_SEQ', ''),
            chassis_service=os.environ.get('IIR_OTA_CHASSIS_SERVICE', 'iir-chassis.service').strip() or 'iir-chassis.service',
            chassis_scope=scope,
            host_restart_unit=os.environ.get('IIR_OTA_HOST_RESTART_UNIT', 'iir.target').strip() or 'iir.target',
        )
