"""Unit tests for ``app.state`` Provisioner, settings and GATT adapter lifecycle.
``app.state`` 配网状态机、运行时配置与 GATT 适配层生命周期的单元测试。
"""

from __future__ import annotations

import json
import logging
import subprocess
import threading
import time
from pathlib import Path
from unittest.mock import MagicMock, patch

import pytest

from app import gatt
from app import state as state_module
from app.settings import Settings
from app.state import Provisioner

_VALID = {'ssid': 'IIR-AP', 'password': 'S3cretPass!'}


class _FakeProvisioner:
    """Minimal Provisioner stand-in for GATT adapter tests.
    GATT 适配层测试用的最小 Provisioner 替身。
    """

    def __init__(self, result=(True, None), snapshot=None):
        self.result = result
        self.snapshot_value = snapshot or {
            'state': 'idle',
            'ipv4': None,
            'web_port': 8443,
            'force_https': True,
            'error': None,
        }
        self.submitted = []

    def submit(self, cfg):
        self.submitted.append(dict(cfg))
        return self.result

    def snapshot(self):
        return dict(self.snapshot_value)


def _wait_for(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return False


@pytest.mark.parametrize(
    'prefs,expected',
    [
        ({}, 8443),
        ({'web_port': 9000}, 9000),
        ({'web_port': '9000'}, 9000),
        ({'web_port': 'bad'}, 8443),
        ({'web_port': None}, 8443),
        ({'web_port': 0}, 8443),
        ({'web_port': 70000}, 8443),
    ],
)
def test_prefs_port_normalization(prefs, expected):
    assert state_module._prefs_port(prefs) == expected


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
        ({'force_https': ''}, False),
        ({'force_https': 'yes'}, True),
        ({'force_https': 0}, False),
        ({'force_https': 1}, True),
        ({'force_https': None}, False),
    ],
)
def test_prefs_force_https_normalization(prefs, expected):
    assert state_module._prefs_force_https(prefs) is expected


def test_snapshot_defaults_when_prefs_missing(tmp_path):
    provisioner = Provisioner(str(tmp_path / 'missing.json'))
    assert provisioner.snapshot() == {
        'state': 'idle',
        'ipv4': None,
        'web_port': 8443,
        'force_https': True,
        'error': None,
    }


def test_snapshot_merges_preferences_file(tmp_path):
    prefs_path = tmp_path / 'robot_prefs.json'
    prefs_path.write_text(json.dumps({'web_port': 9443, 'force_https': False}))
    provisioner = Provisioner(str(prefs_path))
    snapshot = provisioner.snapshot()
    assert snapshot['web_port'] == 9443
    assert snapshot['force_https'] is False


def test_submit_rejects_invalid_config_without_side_effects(tmp_path):
    calls = []
    provisioner = Provisioner(str(tmp_path / 'missing.json'), connector=calls.append)
    assert provisioner.submit({'ssid': '', 'password': _VALID['password']}) == (
        False,
        'invalid_ssid',
    )
    assert provisioner.snapshot()['state'] == 'idle'
    assert calls == []


def test_submit_while_connecting_returns_busy(tmp_path):
    gate = threading.Event()
    done = threading.Event()

    def connector(cfg):
        gate.wait(5)
        done.set()
        return True, None

    provisioner = Provisioner(str(tmp_path / 'missing.json'), connector=connector)
    assert provisioner.submit(dict(_VALID)) == (True, None)
    assert provisioner.snapshot()['state'] == 'connecting'
    assert provisioner.submit(dict(_VALID)) == (False, 'busy')
    gate.set()
    assert done.wait(5)


def test_submit_success_reaches_connected_with_ipv4(tmp_path):
    gate = threading.Event()
    terminal = threading.Event()
    snapshots = []

    def on_change(snapshot):
        snapshots.append(snapshot)
        if snapshot['state'] in ('connected', 'failed'):
            terminal.set()

    def connector(cfg):
        gate.wait(5)
        return True, None

    provisioner = Provisioner(
        str(tmp_path / 'missing.json'), connector=connector, on_change=on_change
    )
    with patch('app.state.read_ipv4', return_value='192.168.1.50'):
        assert provisioner.submit(dict(_VALID)) == (True, None)
        gate.set()
        assert terminal.wait(5)

    assert snapshots[0]['state'] == 'connecting'
    assert snapshots[-1]['state'] == 'connected'
    assert snapshots[-1]['ipv4'] == '192.168.1.50'
    assert provisioner.snapshot() == {
        'state': 'connected',
        'ipv4': '192.168.1.50',
        'web_port': 8443,
        'force_https': True,
        'error': None,
    }


def test_submit_failure_reaches_failed_with_backend_code(tmp_path):
    terminal = threading.Event()
    snapshots = []

    def on_change(snapshot):
        snapshots.append(snapshot)
        if snapshot['state'] in ('connected', 'failed'):
            terminal.set()

    provisioner = Provisioner(
        str(tmp_path / 'missing.json'),
        connector=lambda cfg: (False, 'nmcli_failed'),
        on_change=on_change,
    )
    assert provisioner.submit(dict(_VALID)) == (True, None)
    assert terminal.wait(5)
    assert snapshots[-1]['state'] == 'failed'
    assert snapshots[-1]['error'] == 'nmcli_failed'
    assert snapshots[-1]['ipv4'] is None


def test_submit_failure_without_code_defaults_to_nmcli_failed(tmp_path):
    terminal = threading.Event()
    snapshots = []

    def on_change(snapshot):
        snapshots.append(snapshot)
        if snapshot['state'] in ('connected', 'failed'):
            terminal.set()

    provisioner = Provisioner(
        str(tmp_path / 'missing.json'),
        connector=lambda cfg: (False, None),
        on_change=on_change,
    )
    assert provisioner.submit(dict(_VALID)) == (True, None)
    assert terminal.wait(5)
    assert snapshots[-1]['error'] == 'nmcli_failed'


def test_connector_exception_maps_to_failed_without_crash(tmp_path, caplog):
    caplog.set_level(logging.ERROR, logger='app.state')
    terminal = threading.Event()
    snapshots = []

    def on_change(snapshot):
        snapshots.append(snapshot)
        if snapshot['state'] in ('connected', 'failed'):
            terminal.set()

    def connector(cfg):
        raise RuntimeError('backend exploded')

    provisioner = Provisioner(
        str(tmp_path / 'missing.json'), connector=connector, on_change=on_change
    )
    assert provisioner.submit(dict(_VALID)) == (True, None)
    assert terminal.wait(5)
    assert snapshots[-1]['state'] == 'failed'
    assert snapshots[-1]['error'] == 'nmcli_failed'
    assert 'wifi connector raised an unexpected error' in caplog.text


def test_callback_failure_never_breaks_state_machine(tmp_path, caplog):
    caplog.set_level(logging.ERROR, logger='app.state')
    seen = []
    done = threading.Event()

    def on_change(snapshot):
        seen.append(snapshot['state'])
        raise RuntimeError('notify boom')

    def connector(cfg):
        done.set()
        return True, None

    provisioner = Provisioner(
        str(tmp_path / 'missing.json'), connector=connector, on_change=on_change
    )
    assert provisioner.submit(dict(_VALID)) == (True, None)
    assert done.wait(5)
    assert _wait_for(lambda: provisioner.snapshot()['state'] == 'connected')
    assert seen[0] == 'connecting'
    assert 'connected' in seen
    assert 'provisioning change callback failed' in caplog.text


def test_settings_defaults(monkeypatch):
    for name in (
        'IIR_BLE_ADAPTER',
        'IIR_BLE_NMCLI_BIN',
        'IIR_BLE_MAX_PAYLOAD',
        'IIR_BLE_PROTO_VER',
        'IIR_BLE_NAME_PREFIX',
        'IIR_BLE_FW_VERSION',
        'IIR_BLE_BAND',
        'IIR_BLE_CONNECT_TIMEOUT',
        'IIR_PREFS_FILE',
    ):
        monkeypatch.delenv(name, raising=False)

    settings = Settings.from_env()
    assert settings.adapter == 'hci0'
    assert settings.nmcli_bin == 'nmcli'
    assert settings.max_payload == 2048
    assert settings.proto_ver == 1
    assert settings.name_prefix == 'XZCIT-IIR-'
    assert settings.fw_version == ''
    assert settings.band == 'bg'
    assert settings.connect_timeout == 30.0
    assert settings.prefs_path == Path('/opt/iir/shared/state/robot_prefs.json')


def test_settings_env_overrides(monkeypatch):
    monkeypatch.setenv('IIR_BLE_ADAPTER', '  hci1 ')
    monkeypatch.setenv('IIR_BLE_NMCLI_BIN', '/usr/bin/nmcli')
    monkeypatch.setenv('IIR_BLE_MAX_PAYLOAD', '512')
    monkeypatch.setenv('IIR_BLE_PROTO_VER', '2')
    monkeypatch.setenv('IIR_BLE_NAME_PREFIX', 'IIR-')
    monkeypatch.setenv('IIR_BLE_FW_VERSION', ' 1.2.3 ')
    monkeypatch.setenv('IIR_BLE_BAND', 'b')
    monkeypatch.setenv('IIR_BLE_CONNECT_TIMEOUT', '45')
    monkeypatch.setenv('IIR_PREFS_FILE', '~/robot_prefs.json')

    settings = Settings.from_env()
    assert settings.adapter == 'hci1'
    assert settings.nmcli_bin == '/usr/bin/nmcli'
    assert settings.max_payload == 512
    assert settings.proto_ver == 2
    assert settings.name_prefix == 'IIR-'
    assert settings.fw_version == '1.2.3'
    assert settings.band == 'b'
    assert settings.connect_timeout == 45.0
    assert settings.prefs_path == Path('~/robot_prefs.json').expanduser()


@pytest.mark.parametrize(
    'name,raw,expected',
    [
        ('IIR_BLE_MAX_PAYLOAD', 'abc', 2048),
        ('IIR_BLE_MAX_PAYLOAD', '0', 2048),
        ('IIR_BLE_PROTO_VER', '0', 1),
        ('IIR_BLE_CONNECT_TIMEOUT', '0', 30.0),
    ],
)
def test_settings_invalid_values_fall_back(monkeypatch, name, raw, expected):
    for candidate in ('IIR_BLE_MAX_PAYLOAD', 'IIR_BLE_PROTO_VER', 'IIR_BLE_CONNECT_TIMEOUT'):
        monkeypatch.delenv(candidate, raising=False)
    monkeypatch.setenv(name, raw)
    settings = Settings.from_env()
    attribute = {
        'IIR_BLE_MAX_PAYLOAD': 'max_payload',
        'IIR_BLE_PROTO_VER': 'proto_ver',
        'IIR_BLE_CONNECT_TIMEOUT': 'connect_timeout',
    }[name]
    assert getattr(settings, attribute) == expected


def test_available_false_when_dbus_module_missing(monkeypatch):
    monkeypatch.setattr(gatt, '_DBUS_AVAILABLE', False)
    assert gatt.available() is False


def test_available_true_with_system_bus_address(monkeypatch):
    monkeypatch.setattr(gatt, '_DBUS_AVAILABLE', True)
    monkeypatch.setenv('DBUS_SYSTEM_BUS_ADDRESS', 'unix:path=/run/dbus/system_bus_socket')
    assert gatt.available() is True


def test_available_falls_back_to_socket_path(monkeypatch):
    monkeypatch.setattr(gatt, '_DBUS_AVAILABLE', True)
    monkeypatch.delenv('DBUS_SYSTEM_BUS_ADDRESS', raising=False)
    with patch('app.gatt.os.path.exists', return_value=True) as exists:
        assert gatt.available() is True
    exists.assert_called_once_with('/run/dbus/system_bus_socket')
    with patch('app.gatt.os.path.exists', return_value=False):
        assert gatt.available() is False


def _make_server(tmp_path, max_payload=2048, provisioner=None):
    settings = Settings(max_payload=max_payload, prefs_path=tmp_path / 'prefs.json')
    fake = provisioner or _FakeProvisioner()
    server = gatt.GattServer(settings, fake, lambda token: token == 'good-token')
    return server, fake, settings


def test_gatt_start_raises_when_dbus_unavailable(tmp_path):
    server, _, _ = _make_server(tmp_path)
    with patch('app.gatt.available', return_value=False):
        with pytest.raises(RuntimeError) as excinfo:
            server.start()
    assert str(excinfo.value) == 'dbus or bluez unavailable'


def test_gatt_stop_without_event_loop_is_noop(tmp_path):
    server, _, _ = _make_server(tmp_path)
    server.stop()


def test_gatt_stop_dispatches_shutdown_to_loop(tmp_path):
    server, _, _ = _make_server(tmp_path)
    loop = MagicMock()
    thread = MagicMock()
    bus = MagicMock()
    server._loop = loop
    server._thread = thread
    server._bus = bus
    server._started = True

    server.stop()

    loop.call_soon_threadsafe.assert_called_once()
    shutdown = loop.call_soon_threadsafe.call_args.args[0]
    shutdown()
    bus.disconnect.assert_called_once_with()
    loop.stop.assert_called_once_with()
    thread.join.assert_called_once_with(timeout=5)
    assert server._loop is None
    assert server._started is False


def test_gatt_notify_without_loop_is_noop(tmp_path):
    server, _, _ = _make_server(tmp_path)
    server.notify('uuid', b'payload')


def test_gatt_notify_when_not_started_is_noop(tmp_path):
    server, _, _ = _make_server(tmp_path)
    server._loop = MagicMock()
    server._started = False
    server.notify('uuid', b'payload')
    server._loop.call_soon_threadsafe.assert_not_called()


def test_gatt_notify_emits_to_registered_characteristic(tmp_path):
    server, _, _ = _make_server(tmp_path)
    characteristic = MagicMock()
    server._loop = MagicMock()
    server._started = True
    server._chars = {'char-uuid': characteristic}

    server.notify('char-uuid', b'{"state":"connecting"}')

    server._loop.call_soon_threadsafe.assert_called_once()
    emit = server._loop.call_soon_threadsafe.call_args.args[0]
    emit()
    characteristic.set_value.assert_called_once_with(b'{"state":"connecting"}')


def test_gatt_notify_unknown_characteristic_is_noop(tmp_path):
    server, _, _ = _make_server(tmp_path)
    server._loop = MagicMock()
    server._started = True
    server._chars = {}

    server.notify('missing', b'payload')
    emit = server._loop.call_soon_threadsafe.call_args.args[0]
    emit()


def test_current_ssid_reads_active_network(tmp_path):
    server, _, _ = _make_server(tmp_path)
    completed = subprocess.CompletedProcess(
        args=['nmcli'], returncode=0, stdout='no:Other\nyes:Home\\:Net\n', stderr=''
    )
    with patch('app.gatt.run_nmcli', return_value=completed) as run:
        assert server._current_ssid() == 'Home:Net'
    run.assert_called_once_with(['-t', '-f', 'ACTIVE,SSID', 'dev', 'wifi', 'list'], timeout=5.0)


def test_current_ssid_none_on_failure(tmp_path):
    server, _, _ = _make_server(tmp_path)
    completed = subprocess.CompletedProcess(args=['nmcli'], returncode=1, stdout='', stderr='')
    with patch('app.gatt.run_nmcli', return_value=completed):
        assert server._current_ssid() is None
    with patch('app.gatt.run_nmcli', side_effect=OSError('no nmcli')):
        assert server._current_ssid() is None


def test_current_ssid_skips_blank_ssid(tmp_path):
    server, _, _ = _make_server(tmp_path)
    completed = subprocess.CompletedProcess(args=['nmcli'], returncode=0, stdout='yes:\n', stderr='')
    with patch('app.gatt.run_nmcli', return_value=completed):
        assert server._current_ssid() is None


def test_read_status_returns_encoded_summary(tmp_path):
    server, _, settings = _make_server(tmp_path)
    with patch('app.gatt.socket.gethostname', return_value='orangepi'), \
         patch.object(server, '_current_ssid', return_value='IIR-AP'), \
         patch('app.gatt.read_ipv4', return_value='192.168.1.42'), \
         patch('app.gatt.read_prefs', return_value={'web_port': 9443, 'force_https': False}), \
         patch('app.gatt.read_battery', return_value=(12.4, 87)):
        payload = server._read_status()

    assert json.loads(payload) == {
        'hostname': 'orangepi',
        'wifi_ssid': 'IIR-AP',
        'ipv4': '192.168.1.42',
        'web_port': 9443,
        'force_https': False,
        'battery_v': 12.4,
        'battery_pct': 87,
        'fw_version': settings.fw_version,
        'ble_proto_ver': 1,
    }


def test_read_scan_encodes_sorted_scan(tmp_path):
    server, _, _ = _make_server(tmp_path)
    networks = [{'ssid': 'IIR-AP', 'signal': 82, 'security': 'WPA2', 'in_use': True}]
    with patch('app.gatt.scan_wifi', return_value=networks):
        payload = server._read_scan()
    assert json.loads(payload) == {'networks': networks}


def test_read_result_encodes_provisioner_snapshot(tmp_path):
    fake = _FakeProvisioner(
        snapshot={
            'state': 'connected',
            'ipv4': '10.0.0.5',
            'web_port': 8443,
            'force_https': True,
            'error': None,
        }
    )
    server, _, _ = _make_server(tmp_path, provisioner=fake)
    assert json.loads(server._read_result()) == fake.snapshot_value


def test_notify_error_annotates_snapshot(tmp_path):
    server, _, _ = _make_server(tmp_path)
    with patch.object(server, 'notify') as notify:
        server._notify_error('payload_too_large')
    notify.assert_called_once()
    char_uuid, payload = notify.call_args.args
    assert char_uuid == '5f0c0005-9d2a-4e6b-8c3f-0a1b2c3d4e5f'
    assert json.loads(payload)['error'] == 'payload_too_large'