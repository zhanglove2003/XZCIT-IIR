"""Unit tests for ``BLE.app.status`` best-effort collectors and summary building.
``BLE.app.status`` 尽力而为采集器与状态摘要构建的单元测试。
"""

from __future__ import annotations

import json
from pathlib import Path
from unittest.mock import patch

import pytest

from BLE.app import status
from BLE.app.state import Provisioner
from iir_common.robot_preferences import load_prefs


def test_read_prefs_missing_file_returns_empty(tmp_path):
    assert load_prefs(tmp_path / 'nope.json') == {}


def test_read_prefs_invalid_json_returns_empty(tmp_path):
    path = tmp_path / 'prefs.json'
    path.write_text('not-json')
    assert load_prefs(path) == {}


def test_read_prefs_non_dict_returns_empty(tmp_path):
    path = tmp_path / 'prefs.json'
    path.write_text('[1, 2, 3]')
    assert load_prefs(path) == {}


def test_read_prefs_returns_object(tmp_path):
    path = tmp_path / 'prefs.json'
    path.write_text('{"web_port":9000,"camera_name":"小车"}', encoding='utf-8')
    assert load_prefs(str(path)) == {'web_port': 9000, 'camera_name': '小车'}


@pytest.mark.parametrize('name', ['default', 'updated'])
def test_ble_payloads_use_persisted_web_preferences(name):
    fixture = (Path(__file__).resolve().parents[2]
               / 'Web-Next/deploy/fixtures/robot-prefs' / f'{name}.json')
    expected = json.loads(fixture.read_text(encoding='utf-8'))
    summary = status.build_status('iir', None, None, load_prefs(fixture), (None, None), '')
    snapshot = Provisioner(str(fixture)).snapshot()
    for payload in (summary, snapshot):
        assert payload['web_port'] == expected['web_port']
        assert payload['force_https'] is expected['force_https']


@pytest.mark.parametrize(
    'prefs,expected',
    [
        ({}, 8443),
        ({'web_port': 9443}, 9443),
        ({'web_port': '9443'}, 9443),
        ({'web_port': 'bad'}, 8443),
        ({'web_port': None}, 8443),
        ({'web_port': float('inf')}, 8443),
        ({'web_port': float('-inf')}, 8443),
        ({'web_port': float('nan')}, 8443),
        ({'web_port': 0}, 8443),
        ({'web_port': 1}, 1),
        ({'web_port': 65535}, 65535),
        ({'web_port': 65536}, 8443),
    ],
)
def test_ble_payloads_report_normalized_web_port(tmp_path, prefs, expected):
    prefs_path = tmp_path / 'robot_prefs.json'
    prefs_path.write_text(json.dumps(prefs), encoding='utf-8')

    assert status.build_status('iir', None, None, prefs, (None, None), '')['web_port'] == expected
    assert Provisioner(str(prefs_path)).snapshot()['web_port'] == expected


def test_ble_reads_overflowing_json_exponent_as_invalid_port(tmp_path):
    path = tmp_path / 'prefs.json'
    path.write_text('{"web_port": 1e999, "force_https": false}', encoding='utf-8')
    snapshot = Provisioner(str(path)).snapshot()
    assert (snapshot['web_port'], snapshot['force_https']) == (8443, False)


@pytest.mark.parametrize(
    'prefs,expected',
    [
        ({}, True),
        ({'force_https': True}, True),
        ({'force_https': False}, False),
        ({'force_https': 'false'}, False),
        ({'force_https': '0'}, False),
        ({'force_https': 'no'}, False),
        ({'force_https': 'off'}, False),
        ({'force_https': ' OFF '}, False),
        ({'force_https': ''}, False),
        ({'force_https': 'true'}, True),
        ({'force_https': 'yes'}, True),
        ({'force_https': 0}, False),
        ({'force_https': 1}, True),
        ({'force_https': None}, False),
    ],
)
def test_ble_payloads_report_normalized_https_preference(tmp_path, prefs, expected):
    prefs_path = tmp_path / 'robot_prefs.json'
    prefs_path.write_text(json.dumps(prefs), encoding='utf-8')

    assert status.build_status('iir', None, None, prefs, (None, None), '')['force_https'] is expected
    assert Provisioner(str(prefs_path)).snapshot()['force_https'] is expected


def test_read_battery_converts_microvolts(tmp_path):
    power = tmp_path / 'battery'
    power.mkdir()
    (power / 'voltage_now').write_text('12345678\n')
    (power / 'capacity').write_text('87\n')
    with patch('BLE.app.status.glob.glob', return_value=[str(power)]):
        assert status.read_battery() == (12.35, 87)


def test_read_battery_partial_sources(tmp_path):
    capacity_only = tmp_path / 'capacity_only'
    capacity_only.mkdir()
    (capacity_only / 'capacity').write_text('84\n')
    with patch('BLE.app.status.glob.glob', return_value=[str(capacity_only)]):
        assert status.read_battery() == (None, 84)


def test_read_battery_merges_sources_across_directories(tmp_path):
    only_capacity = tmp_path / 'a'
    only_voltage = tmp_path / 'b'
    only_capacity.mkdir()
    only_voltage.mkdir()
    (only_capacity / 'capacity').write_text('60\n')
    (only_voltage / 'voltage_now').write_text('11000000\n')
    with patch('BLE.app.status.glob.glob',
               return_value=[str(only_capacity), str(only_voltage)]):
        assert status.read_battery() == (11.0, 60)


def test_read_battery_invalid_contents_returns_none(tmp_path):
    power = tmp_path / 'battery'
    power.mkdir()
    (power / 'voltage_now').write_text('nan\n')
    (power / 'capacity').write_text('xx\n')
    with patch('BLE.app.status.glob.glob', return_value=[str(power)]):
        assert status.read_battery() == (None, None)


def test_read_battery_without_sources_returns_none():
    with patch('BLE.app.status.glob.glob', return_value=[]):
        assert status.read_battery() == (None, None)


@pytest.mark.parametrize(
    'value,expected',
    [(None, None), ('', None), ('IIR-AP', 'IIR-AP'), (42, '42')],
)
def test_str_or_none(value, expected):
    assert status._str_or_none(value) == expected


def test_build_status_full_payload():
    result = status.build_status(
        'orangepi',
        'IIR-AP',
        '192.168.1.42',
        {'web_port': 9443, 'force_https': False},
        (12.4, 87),
        '1.2.3',
    )
    assert result == {
        'hostname': 'orangepi',
        'wifi_ssid': 'IIR-AP',
        'ipv4': '192.168.1.42',
        'web_port': 9443,
        'force_https': False,
        'battery_v': 12.4,
        'battery_pct': 87,
        'fw_version': '1.2.3',
        'ble_proto_ver': 1,
    }


def test_build_status_defaults_for_missing_sources():
    result = status.build_status('orangepi', None, None, {}, (None, None), '')
    assert result['wifi_ssid'] is None
    assert result['ipv4'] is None
    assert result['web_port'] == 8443
    assert result['force_https'] is True
    assert result['battery_v'] is None
    assert result['battery_pct'] is None
    assert result['fw_version'] == ''
    assert result['ble_proto_ver'] == 1
