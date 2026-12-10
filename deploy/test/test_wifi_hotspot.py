"""Checks for installation of the NetworkManager fallback hotspot."""

import os
from pathlib import Path
import subprocess


SCRIPT = Path(__file__).resolve().parents[1] / 'configure-wifi-hotspot.sh'


def run_installer(tmp_path, *, profiles='', host='iir-4', device='wifi', list_status=0):
    tools = tmp_path / 'bin'
    tools.mkdir()
    call_log = tmp_path / 'calls'
    nmcli = tools / 'nmcli'
    nmcli.write_text('''#!/usr/bin/env python3
import json, os, sys
with open(os.environ['CALL_LOG'], 'a') as log:
    log.write(json.dumps(sys.argv[1:]) + '\\n')
if sys.argv[1:] == ['-g', 'GENERAL.TYPE', 'device', 'show', 'wlan0']:
    print(os.environ['DEVICE_TYPE'])
elif sys.argv[1:] == ['-g', 'NAME', 'connection', 'show']:
    print(os.environ['PROFILES'], end='')
    raise SystemExit(int(os.environ['LIST_STATUS']))
''')
    nmcli.chmod(0o755)
    hostname = tools / 'hostname'
    hostname.write_text('#!/bin/sh\nprintf "%s\\n" "$TEST_HOSTNAME"\n')
    hostname.chmod(0o755)
    env = os.environ | {'TEST_COMMANDS': tools.as_posix(), 'CALL_LOG': str(call_log),
                        'DEVICE_TYPE': device, 'PROFILES': profiles,
                        'TEST_HOSTNAME': host, 'LIST_STATUS': str(list_status)}
    env.pop('BASH_ENV', None)
    result = subprocess.run(
        ['bash', '-ec', 'tools=$(cd "$TEST_COMMANDS" && pwd)\n'
         'export PATH="$tools:$PATH"\n'
         'test "$(command -v nmcli)" = "$tools/nmcli"\n'
         'test "$(command -v hostname)" = "$tools/hostname"\n'
         'exec bash "$1"', 'bash', str(SCRIPT)],
        input=b'example-test-password\n', env=env, capture_output=True,
    )
    import json
    calls = [json.loads(line) for line in call_log.read_text().splitlines()] if call_log.exists() else []
    return result, calls


LOOKUP_CALLS = [
    ['-g', 'GENERAL.TYPE', 'device', 'show', 'wlan0'],
    ['-g', 'NAME', 'connection', 'show'],
]


def test_creates_low_priority_hotspot_without_disrupting_existing_connection(tmp_path):
    result, calls = run_installer(tmp_path, profiles='Redmi_5G\nZ\n')
    assert result.returncode == 0, result.stderr
    additions = [call for call in calls if call[:2] == ['connection', 'add']]
    assert len(additions) == 1
    args = additions[0]
    for key, value in {'ifname': 'wlan0', 'con-name': 'iir-fallback-hotspot',
                       'ssid': 'iir-4', '802-11-wireless.mode': 'ap',
                       '802-11-wireless.band': 'bg',
                       '802-11-wireless-security.key-mgmt': 'wpa-psk',
                       '802-11-wireless-security.proto': 'rsn',
                       '802-11-wireless-security.psk': 'example-test-password',
                       'ipv4.method': 'shared', 'ipv4.addresses': '10.42.0.1/24',
                       'ipv6.method': 'disabled', 'connection.autoconnect': 'yes',
                       'connection.autoconnect-priority': '-999'}.items():
        assert args[args.index(key) + 1] == value
    assert not any(call[:2] in (['connection', 'up'], ['connection', 'down']) for call in calls)


def test_refuses_to_replace_an_existing_hotspot_profile(tmp_path):
    result, calls = run_installer(tmp_path, profiles='Redmi_5G\niir-fallback-hotspot\n')
    assert result.returncode != 0
    assert calls == LOOKUP_CALLS
    assert '已存在'.encode() in result.stderr


def test_rejects_invalid_ssid_before_changing_network(tmp_path):
    result, calls = run_installer(tmp_path, host='x' * 33)
    assert result.returncode != 0
    assert calls == []
    assert '主机名不能用作 Wi-Fi 名称'.encode() in result.stderr


def test_does_not_add_profile_if_nmcli_cannot_list_connections(tmp_path):
    result, calls = run_installer(tmp_path, list_status=1)
    assert result.returncode != 0
    assert calls == LOOKUP_CALLS
