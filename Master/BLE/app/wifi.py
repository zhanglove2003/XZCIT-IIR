"""Wi-Fi configuration validation and the ``nmcli`` backend.
Wi-Fi 配置校验与 ``nmcli`` 后端。

All subprocess calls use argument arrays; launching through a shell is
forbidden; validation always runs before any command is executed.
所有子进程调用均使用参数数组；禁止经由 shell 执行；命令执行前先完成校验。
"""

from __future__ import annotations

import ipaddress
import logging
import os
import socket
import subprocess

from .protocol import sort_scan

_LOGGER = logging.getLogger(__name__)


def nmcli_bin() -> str:
    """Return the configured ``nmcli`` executable path.
    返回配置的 ``nmcli`` 可执行文件路径。
    """
    return os.environ.get('IIR_BLE_NMCLI_BIN', 'nmcli').strip() or 'nmcli'


def _connect_timeout() -> float:
    """Return the nmcli connect timeout in seconds from the environment.
    从环境变量返回 nmcli 连接超时（秒）。
    """
    raw = os.environ.get('IIR_BLE_CONNECT_TIMEOUT', '').strip()
    if not raw:
        return 30.0
    try:
        value = float(raw)
    except ValueError:
        return 30.0
    return value if value > 0 else 30.0


def _valid_ipv4(value: str) -> bool:
    try:
        ipaddress.IPv4Address(value)
    except (ipaddress.AddressValueError, ValueError):
        return False
    return True


def _normalize_dns(value) -> str | None:
    """Return a comma-separated IPv4 DNS list, or ``None`` when invalid.
    返回逗号分隔的 IPv4 DNS 列表，非法时返回 ``None``。
    """
    if isinstance(value, (list, tuple)):
        items = [str(item).strip() for item in value if str(item).strip()]
    elif isinstance(value, str):
        items = [item.strip() for item in value.replace(';', ',').split(',') if item.strip()]
    else:
        return None
    if not items or not all(_valid_ipv4(item) for item in items):
        return None
    return ','.join(items)


def validate_config(cfg: dict) -> tuple[dict | None, str | None]:
    """Validate and normalize a Wi-Fi config object.
    校验并规范化 Wi-Fi 配置对象。

    Returns ``(normalized, None)`` on success or ``(None, code)`` on failure.
    成功返回 ``(normalized, None)``，失败返回 ``(None, code)``。
    """
    if not isinstance(cfg, dict):
        return None, 'invalid_ssid'

    ssid = cfg.get('ssid')
    if not isinstance(ssid, str):
        return None, 'invalid_ssid'
    try:
        ssid_bytes = ssid.encode('utf-8')
    except UnicodeEncodeError:
        return None, 'invalid_ssid'
    if not ssid or len(ssid_bytes) > 32:
        return None, 'invalid_ssid'
    if any(char in ssid for char in ('\x00', '\n', '\r')):
        return None, 'invalid_ssid'

    password = cfg.get('password')
    if not isinstance(password, str):
        return None, 'invalid_password'
    if not 8 <= len(password) <= 63:
        return None, 'invalid_password'
    if any(char in password for char in ('\x00', '\n', '\r')):
        return None, 'invalid_password'

    normalized: dict = {'ssid': ssid, 'password': password}

    token = cfg.get('token')
    if isinstance(token, str) and token:
        normalized['token'] = token

    ip_cidr = cfg.get('ip_cidr')
    if ip_cidr not in (None, ''):
        if not isinstance(ip_cidr, str) or '/' not in ip_cidr:
            return None, 'invalid_ip'
        try:
            ipaddress.IPv4Interface(ip_cidr.strip())
        except (ipaddress.AddressValueError, ValueError):
            return None, 'invalid_ip'
        normalized['ip_cidr'] = ip_cidr.strip()

    gateway = cfg.get('gateway')
    if gateway not in (None, ''):
        if not isinstance(gateway, str) or not _valid_ipv4(gateway.strip()):
            return None, 'invalid_gateway'
        if 'ip_cidr' not in normalized:
            # A gateway is only meaningful together with a static address.
            # 网关仅在配置静态地址时才有意义。
            return None, 'invalid_ip'
        normalized['gateway'] = gateway.strip()

    dns = cfg.get('dns')
    if dns not in (None, ''):
        normalized_dns = _normalize_dns(dns)
        if normalized_dns is None:
            return None, 'invalid_dns'
        normalized['dns'] = normalized_dns

    return normalized, None


def build_scan_args() -> list[str]:
    """Build the terse ``nmcli`` scan argument list.
    构建简洁模式的 ``nmcli`` 扫描参数列表。
    """
    return ['-t', '-f', 'SSID,SIGNAL,SECURITY,IN-USE', 'dev', 'wifi', 'list']


def _split_terse(line: str) -> list[str]:
    """Split a terse ``nmcli`` line on unescaped colons.
    按未转义的冒号切分简洁模式 ``nmcli`` 行。
    """
    fields: list[str] = []
    current: list[str] = []
    index = 0
    while index < len(line):
        char = line[index]
        if char == '\\' and index + 1 < len(line):
            current.append(line[index + 1])
            index += 2
            continue
        if char == ':':
            fields.append(''.join(current))
            current = []
            index += 1
            continue
        current.append(char)
        index += 1
    fields.append(''.join(current))
    return fields


def parse_scan(stdout: str) -> list[dict]:
    """Parse ``nmcli -t`` scan output into structured entries.
    将 ``nmcli -t`` 扫描输出解析为结构化条目。
    """
    entries: list[dict] = []
    for line in str(stdout or '').splitlines():
        if not line:
            continue
        fields = _split_terse(line)
        if len(fields) < 4:
            continue
        try:
            signal = int(fields[1].strip())
        except ValueError:
            continue
        entries.append({
            'ssid': fields[0],
            'signal': signal,
            'security': fields[2],
            'in_use': fields[3].strip() in ('*', 'yes', 'true'),
        })
    return entries


def build_connect_args(cfg: dict) -> list[str]:
    """Build the ``nmcli`` connect argument list for a normalized config.
    为规范化配置构建 ``nmcli`` 连接参数列表。
    """
    args = ['dev', 'wifi', 'connect', cfg['ssid'], 'password', cfg['password']]
    if cfg.get('ip_cidr'):
        args.extend(['ip4', cfg['ip_cidr']])
        if cfg.get('gateway'):
            args.extend(['gw4', cfg['gateway']])
    if cfg.get('dns'):
        args.extend(['ipv4.dns', cfg['dns']])
    return args


def run_nmcli(args: list[str], timeout: float = 30.0) -> subprocess.CompletedProcess:
    """Run ``nmcli`` with an argument array (never a shell).
    以参数数组运行 ``nmcli``（绝不经过 shell）。
    """
    return subprocess.run(
        [nmcli_bin(), *args],
        capture_output=True,
        text=True,
        timeout=timeout,
        check=False,
    )


def current_ssid() -> str | None:
    """Read the active SSID, or return ``None`` when the status query fails.
    读取当前连接的 SSID，查询失败时返回 ``None``。
    """
    try:
        result = run_nmcli(['-t', '-f', 'ACTIVE,SSID', 'dev', 'wifi', 'list'], timeout=5.0)
    except Exception:  # noqa: BLE001 - status must stay best effort
        return None
    if result.returncode != 0:
        return None
    for line in str(result.stdout or '').splitlines():
        active, separator, ssid = line.partition(':')
        if not separator or active.strip().lower() != 'yes':
            continue
        # The legacy status query treats the whole remainder as a single SSID.
        ssid = ssid.replace('\\:', ':').replace('\\\\', '\\').strip()
        if ssid:
            return ssid
    return None


def _ipv4_from_nmcli() -> str | None:
    try:
        result = run_nmcli(['-t', '-f', 'IP4.ADDRESS', 'dev', 'show'], timeout=5.0)
    except (subprocess.TimeoutExpired, OSError):
        return None
    if result.returncode != 0:
        return None
    for line in str(result.stdout or '').splitlines():
        _, separator, value = line.partition(':')
        if not separator:
            continue
        address = value.strip().split('/')[0].strip()
        if address != '127.0.0.1' and _valid_ipv4(address):
            return address
    return None


def _ipv4_from_socket() -> str | None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.settimeout(0.5)
        sock.connect(('8.8.8.8', 80))
        address = sock.getsockname()[0]
        return address if address != '127.0.0.1' else None
    except OSError:
        return None
    finally:
        sock.close()


def read_ipv4() -> str | None:
    """Return the current non-loopback IPv4 address, if any.
    返回当前非回环 IPv4 地址（若存在）。
    """
    address = _ipv4_from_nmcli()
    if address:
        return address
    return _ipv4_from_socket()


def scan_wifi() -> list[dict]:
    """Run a Wi-Fi scan, parse it, and return the strongest 15 entries.
    执行 Wi-Fi 扫描、解析并返回信号最强的前 15 条。
    """
    try:
        result = run_nmcli(build_scan_args())
    except (subprocess.TimeoutExpired, OSError) as exc:
        _LOGGER.warning('wifi scan failed: %s', type(exc).__name__)
        return []
    if result.returncode != 0:
        _LOGGER.warning('wifi scan exited with rc=%s', result.returncode)
        return []
    return sort_scan(parse_scan(result.stdout), limit=15)


def connect_wifi(cfg: dict) -> tuple[bool, str | None]:
    """Validate and connect to Wi-Fi; secrets never reach the logs.
    校验并连接 Wi-Fi；密钥绝不进入日志。

    Returns ``(True, None)`` on success or ``(False, code)`` on failure.
    成功返回 ``(True, None)``，失败返回 ``(False, code)``。
    """
    normalized, error = validate_config(cfg)
    if error is not None:
        return False, error
    try:
        result = run_nmcli(build_connect_args(normalized), timeout=_connect_timeout())
    except (subprocess.TimeoutExpired, OSError) as exc:
        _LOGGER.warning('nmcli connect failed: %s', type(exc).__name__)
        return False, 'nmcli_failed'
    if result.returncode != 0:
        # stderr may echo connection details, so only record the exit code.
        # stderr 可能回显连接细节，因此只记录退出码。
        _LOGGER.warning('nmcli connect exited with rc=%s', result.returncode)
        return False, 'nmcli_failed'
    return True, None
