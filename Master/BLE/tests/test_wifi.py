"""Unit tests for ``BLE.app.wifi`` validation and the ``nmcli`` backend.
``BLE.app.wifi`` 参数校验与 ``nmcli`` 后端的单元测试。
"""

from __future__ import annotations

import logging
import subprocess
from unittest.mock import patch

import pytest

from BLE.app import wifi

_VALID = {'ssid': 'IIR-AP', 'password': 'S3cretPass!'}
_SECRET = _VALID['password']


def _completed(returncode=0, stdout='', stderr=''):
    return subprocess.CompletedProcess(args=['nmcli'], returncode=returncode,
                                       stdout=stdout, stderr=stderr)


def test_validate_config_rejects_non_dict():
    assert wifi.validate_config(None) == (None, 'invalid_ssid')
    assert wifi.validate_config(['ssid']) == (None, 'invalid_ssid')


@pytest.mark.parametrize(
    'ssid',
    [None, 42, '', 'a' * 33, 'bad\nssid', 'bad\rssid', 'bad\x00ssid'],
)
def test_validate_config_rejects_bad_ssid(ssid):
    cfg = {'ssid': ssid, 'password': _SECRET}
    assert wifi.validate_config(cfg) == (None, 'invalid_ssid')


def test_validate_config_rejects_unencodable_ssid():
    assert wifi.validate_config({'ssid': '\ud800', 'password': _SECRET}) == (
        None,
        'invalid_ssid',
    )


def test_validate_config_accepts_32_byte_ssid():
    ssid = 'a' * 32
    normalized, error = wifi.validate_config({'ssid': ssid, 'password': _SECRET})
    assert error is None
    assert normalized == {'ssid': ssid, 'password': _SECRET}


@pytest.mark.parametrize('password', [None, 12345678, 'short7!', 'p' * 64, 'bad\npass99'])
def test_validate_config_rejects_bad_password(password):
    cfg = {'ssid': 'IIR-AP', 'password': password}
    assert wifi.validate_config(cfg) == (None, 'invalid_password')


def test_validate_config_minimal_success():
    assert wifi.validate_config(dict(_VALID)) == ({'ssid': 'IIR-AP', 'password': _SECRET}, None)


def test_validate_config_keeps_non_empty_token_only():
    cfg = dict(_VALID, token='tok')
    assert wifi.validate_config(cfg)[0]['token'] == 'tok'
    assert 'token' not in wifi.validate_config(dict(_VALID, token=''))[0]
    assert 'token' not in wifi.validate_config(dict(_VALID, token=123))[0]


def test_validate_config_rejects_bad_ip_cidr():
    assert wifi.validate_config(dict(_VALID, ip_cidr='192.168.1.42')) == (None, 'invalid_ip')
    assert wifi.validate_config(dict(_VALID, ip_cidr='999.1.1.1/24')) == (None, 'invalid_ip')
    assert wifi.validate_config(dict(_VALID, ip_cidr=123)) == (None, 'invalid_ip')


def test_validate_config_normalizes_ip_cidr_and_gateway():
    cfg = dict(_VALID, ip_cidr=' 192.168.1.42/24 ', gateway=' 192.168.1.1 ')
    normalized, error = wifi.validate_config(cfg)
    assert error is None
    assert normalized['ip_cidr'] == '192.168.1.42/24'
    assert normalized['gateway'] == '192.168.1.1'


def test_validate_config_rejects_bad_gateway():
    cfg = dict(_VALID, ip_cidr='192.168.1.42/24', gateway='not-an-ip')
    assert wifi.validate_config(cfg) == (None, 'invalid_gateway')


def test_validate_config_rejects_gateway_without_static_ip():
    cfg = dict(_VALID, gateway='192.168.1.1')
    assert wifi.validate_config(cfg) == (None, 'invalid_ip')


def test_validate_config_normalizes_dns_list_and_string():
    as_list = wifi.validate_config(dict(_VALID, dns=['8.8.8.8', ' 1.1.1.1 ']))[0]
    assert as_list['dns'] == '8.8.8.8,1.1.1.1'
    as_string = wifi.validate_config(dict(_VALID, dns='8.8.8.8;1.1.1.1'))[0]
    assert as_string['dns'] == '8.8.8.8,1.1.1.1'


@pytest.mark.parametrize('dns', ['999.1.1.1', ['8.8.8.8', 'bad'], 123, []])
def test_validate_config_rejects_bad_dns(dns):
    assert wifi.validate_config(dict(_VALID, dns=dns)) == (None, 'invalid_dns')


def test_validate_config_empty_optional_values_are_absent():
    cfg = dict(_VALID, ip_cidr='', gateway='', dns='')
    normalized, error = wifi.validate_config(cfg)
    assert error is None
    assert normalized == {'ssid': 'IIR-AP', 'password': _SECRET}


def test_build_scan_args_matches_contract():
    assert wifi.build_scan_args() == [
        '-t',
        '-f',
        'SSID,SIGNAL,SECURITY,IN-USE',
        'dev',
        'wifi',
        'list',
    ]


def test_parse_scan_returns_structured_entries():
    stdout = '\n'.join([
        'IIR-AP:82:WPA2:*',
        'OpenNet:40:--: ',
        'Escaped\\:Name:55:WPA2:true',
        '',
        'too:few:fields',
        'BadSignal:nope:WPA2:no',
    ])
    assert wifi.parse_scan(stdout) == [
        {'ssid': 'IIR-AP', 'signal': 82, 'security': 'WPA2', 'in_use': True},
        {'ssid': 'OpenNet', 'signal': 40, 'security': '--', 'in_use': False},
        {'ssid': 'Escaped:Name', 'signal': 55, 'security': 'WPA2', 'in_use': True},
    ]


def test_parse_scan_empty_output():
    assert wifi.parse_scan('') == []
    assert wifi.parse_scan(None) == []


def test_build_connect_args_dhcp():
    assert wifi.build_connect_args(dict(_VALID)) == [
        'dev', 'wifi', 'connect', 'IIR-AP', 'password', _SECRET,
    ]


def test_build_connect_args_static_ip_and_dns():
    cfg = dict(
        _VALID,
        ip_cidr='192.168.1.42/24',
        gateway='192.168.1.1',
        dns='8.8.8.8,1.1.1.1',
    )
    assert wifi.build_connect_args(cfg) == [
        'dev', 'wifi', 'connect', 'IIR-AP', 'password', _SECRET,
        'ip4', '192.168.1.42/24',
        'gw4', '192.168.1.1',
        'ipv4.dns', '8.8.8.8,1.1.1.1',
    ]


def test_build_connect_args_dns_without_static_ip():
    args = wifi.build_connect_args(dict(_VALID, dns='8.8.8.8'))
    assert args[-2:] == ['ipv4.dns', '8.8.8.8']
    assert 'ip4' not in args


@pytest.mark.parametrize(('override', 'binary'), [
    (None, 'nmcli'), ('   ', 'nmcli'), ('  /usr/bin/nmcli  ', '/usr/bin/nmcli'),
])
def test_run_nmcli_uses_argument_array_without_shell(monkeypatch, override, binary):
    if override is None:
        monkeypatch.delenv('IIR_BLE_NMCLI_BIN', raising=False)
    else:
        monkeypatch.setenv('IIR_BLE_NMCLI_BIN', override)
    sentinel = _completed()
    with patch('BLE.app.wifi.subprocess.run', return_value=sentinel) as run:
        result = wifi.run_nmcli(['dev', 'wifi', 'list'], timeout=7.5)
    assert result is sentinel
    run.assert_called_once_with(
        [binary, 'dev', 'wifi', 'list'],
        capture_output=True,
        text=True,
        timeout=7.5,
        check=False,
    )
    assert 'shell' not in run.call_args.kwargs


@pytest.mark.parametrize(('override', 'timeout'), [
    (None, 30.0), (' ', 30.0), ('invalid', 30.0), ('0', 30.0),
    ('-1', 30.0), (' 0.5 ', 0.5), ('45', 45.0),
])
def test_nmcli_connect_timeout_is_resolved_at_the_command_boundary(monkeypatch, override, timeout):
    if override is None:
        monkeypatch.delenv('IIR_BLE_CONNECT_TIMEOUT', raising=False)
    else:
        monkeypatch.setenv('IIR_BLE_CONNECT_TIMEOUT', override)
    with patch('BLE.app.wifi.subprocess.run', return_value=_completed()) as run:
        assert wifi.connect_wifi(dict(_VALID)) == (True, None)
        assert wifi.scan_wifi() == []
    connect, scan = run.call_args_list
    assert connect.kwargs['timeout'] == timeout
    assert scan.kwargs['timeout'] == 30.0


@pytest.mark.parametrize(('stdout', 'expected'), [
    ('no:Other\nyes:Home\\:Net\n', 'Home:Net'),
    ('yes:\n', None),
    ('yes: \nYeS:  Home\\:Net  \n', 'Home:Net'),
    (r'yes:Lab\\\:Bench', r'Lab\:Bench'),
    (r'yes:Lab\q:Bench', r'Lab\q:Bench'),
])
def test_current_ssid_reads_the_active_network(stdout, expected):
    with patch('BLE.app.wifi.run_nmcli', return_value=_completed(stdout=stdout)) as run:
        assert wifi.current_ssid() == expected
    run.assert_called_once_with(['-t', '-f', 'ACTIVE,SSID', 'dev', 'wifi', 'list'], timeout=5.0)


def test_current_ssid_returns_none_on_failure():
    with patch('BLE.app.wifi.run_nmcli', return_value=_completed(returncode=1)):
        assert wifi.current_ssid() is None
    with patch('BLE.app.wifi.run_nmcli', side_effect=OSError('no nmcli')):
        assert wifi.current_ssid() is None


def test_ipv4_from_nmcli_parses_address():
    stdout = 'eth0:192.168.1.42/24\n'
    with patch('BLE.app.wifi.run_nmcli', return_value=_completed(stdout=stdout)) as run:
        assert wifi._ipv4_from_nmcli() == '192.168.1.42'
    run.assert_called_once_with(['-t', '-f', 'IP4.ADDRESS', 'dev', 'show'], timeout=5.0)


def test_ipv4_from_nmcli_skips_loopback_and_invalid_lines():
    stdout = '\n'.join([
        'lo:127.0.0.1/8',
        'novalue-without-separator',
        'eth0:999.1.1.1/24',
        'eth1:/24',
        'eth2:10.0.0.7/16',
    ])
    with patch('BLE.app.wifi.run_nmcli', return_value=_completed(stdout=stdout)):
        assert wifi._ipv4_from_nmcli() == '10.0.0.7'


def test_ipv4_from_nmcli_returns_none_without_valid_address():
    stdout = 'lo:127.0.0.1/8\nno-separator\neth0:not-an-ip/24\n'
    with patch('BLE.app.wifi.run_nmcli', return_value=_completed(stdout=stdout)):
        assert wifi._ipv4_from_nmcli() is None


def test_ipv4_from_nmcli_returns_none_on_error():
    with patch('BLE.app.wifi.run_nmcli', return_value=_completed(returncode=1)):
        assert wifi._ipv4_from_nmcli() is None
    with patch('BLE.app.wifi.run_nmcli',
               side_effect=subprocess.TimeoutExpired(cmd='nmcli', timeout=5)):
        assert wifi._ipv4_from_nmcli() is None
    with patch('BLE.app.wifi.run_nmcli', side_effect=OSError('no nmcli')):
        assert wifi._ipv4_from_nmcli() is None


class _FakeSocket:
    def __init__(self, address=None, error=None):
        self._address = address or ('127.0.0.1', 0)
        self._error = error
        self.closed = False

    def settimeout(self, value):
        return None

    def connect(self, target):
        if self._error is not None:
            raise self._error

    def getsockname(self):
        return self._address

    def close(self):
        self.closed = True


def test_ipv4_from_socket_returns_non_loopback():
    fake = _FakeSocket(('192.168.1.9', 0))
    with patch('BLE.app.wifi.socket.socket', return_value=fake):
        assert wifi._ipv4_from_socket() == '192.168.1.9'
    assert fake.closed is True


def test_ipv4_from_socket_loopback_returns_none():
    fake = _FakeSocket(('127.0.0.1', 0))
    with patch('BLE.app.wifi.socket.socket', return_value=fake):
        assert wifi._ipv4_from_socket() is None
    assert fake.closed is True


def test_ipv4_from_socket_oserror_returns_none():
    fake = _FakeSocket(error=OSError('network unreachable'))
    with patch('BLE.app.wifi.socket.socket', return_value=fake):
        assert wifi._ipv4_from_socket() is None
    assert fake.closed is True


def test_read_ipv4_prefers_nmcli():
    with patch('BLE.app.wifi._ipv4_from_nmcli', return_value='10.0.0.2'), \
         patch('BLE.app.wifi._ipv4_from_socket') as socket_fallback:
        assert wifi.read_ipv4() == '10.0.0.2'
    socket_fallback.assert_not_called()


def test_read_ipv4_falls_back_to_socket():
    with patch('BLE.app.wifi._ipv4_from_nmcli', return_value=None), \
         patch('BLE.app.wifi._ipv4_from_socket', return_value='10.0.0.3'):
        assert wifi.read_ipv4() == '10.0.0.3'


def test_scan_wifi_sorts_and_truncates(monkeypatch):
    stdout = '\n'.join(f'net{index}:{index}:WPA2:' for index in range(20))
    with patch('BLE.app.wifi.run_nmcli', return_value=_completed(stdout=stdout)):
        networks = wifi.scan_wifi()
    assert len(networks) == 15
    assert [item['signal'] for item in networks] == list(range(19, 4, -1))


def test_scan_wifi_timeout_returns_empty(caplog):
    caplog.set_level(logging.WARNING, logger='BLE.app.wifi')
    with patch('BLE.app.wifi.run_nmcli',
               side_effect=subprocess.TimeoutExpired(cmd='nmcli', timeout=30)):
        assert wifi.scan_wifi() == []
    assert 'wifi scan failed: TimeoutExpired' in caplog.text


def test_scan_wifi_oserror_returns_empty():
    with patch('BLE.app.wifi.run_nmcli', side_effect=OSError('no nmcli')):
        assert wifi.scan_wifi() == []


def test_scan_wifi_nonzero_exit_returns_empty():
    with patch('BLE.app.wifi.run_nmcli', return_value=_completed(returncode=2)):
        assert wifi.scan_wifi() == []


def test_connect_wifi_validates_before_running_any_command():
    with patch('BLE.app.wifi.run_nmcli') as run:
        assert wifi.connect_wifi({'ssid': 'IIR-AP', 'password': 'short'}) == (
            False,
            'invalid_password',
        )
    run.assert_not_called()


def test_connect_wifi_success():
    with patch('BLE.app.wifi.run_nmcli', return_value=_completed()) as run:
        assert wifi.connect_wifi(dict(_VALID)) == (True, None)
    # ``run_nmcli`` is patched here, so the argument list excludes the binary.
    # 此处已打桩 ``run_nmcli``，故参数列表不含可执行文件名。
    assert run.call_args.args[0] == [
        'dev', 'wifi', 'connect', 'IIR-AP', 'password', _SECRET,
    ]


def test_connect_wifi_timeout_reports_nmcli_failed():
    with patch('BLE.app.wifi.run_nmcli',
               side_effect=subprocess.TimeoutExpired(cmd='nmcli', timeout=30)):
        assert wifi.connect_wifi(dict(_VALID)) == (False, 'nmcli_failed')


def test_connect_wifi_oserror_reports_nmcli_failed():
    with patch('BLE.app.wifi.run_nmcli', side_effect=OSError('spawn failed')):
        assert wifi.connect_wifi(dict(_VALID)) == (False, 'nmcli_failed')


def test_connect_wifi_failure_never_logs_secrets(caplog):
    caplog.set_level(logging.DEBUG, logger='BLE.app.wifi')
    with patch('BLE.app.wifi.run_nmcli',
               return_value=_completed(returncode=4, stderr=f'Error: secrets: {_SECRET}')):
        assert wifi.connect_wifi(dict(_VALID, token='admin-token-value')) == (
            False,
            'nmcli_failed',
        )
    assert _SECRET not in caplog.text
    assert 'admin-token-value' not in caplog.text
    assert 'nmcli connect exited with rc=4' in caplog.text
