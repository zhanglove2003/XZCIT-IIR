"""Token authentication, GATT write path and zero-secret-logging tests.
令牌鉴权、GATT 写入路径与密钥零日志测试。
"""

from __future__ import annotations

import json
import logging
from pathlib import Path
import subprocess
import sys
from unittest.mock import MagicMock, patch

import pytest

from BLE.app import gatt
from BLE.app.main import main as run_main
from BLE.app.main import verify_token
from BLE.app.protocol import CHAR_PROV_RESULT_UUID
from BLE.app.settings import Settings

_GOOD_TOKEN = 'good-token'
_SECRET = 'S3cretPass!'


class _FakeProvisioner:
    """Provisioner stand-in that records submissions.
    记录提交内容的 Provisioner 替身。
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

    def mark_failed(self, code):
        self.snapshot_value['state'] = 'failed'
        self.snapshot_value['error'] = code

    def snapshot(self):
        return dict(self.snapshot_value)


def _make_server(tmp_path, max_payload=2048, provisioner=None, verify=None):
    settings = Settings(max_payload=max_payload, prefs_path=tmp_path / 'prefs.json')
    fake = provisioner or _FakeProvisioner()
    checker = verify or (lambda token: token == _GOOD_TOKEN)
    return gatt.GattServer(settings, fake, checker), fake


def _fragment(cfg, flag=b'\x00'):
    return flag + json.dumps(cfg).encode('utf-8')


def _valid_cfg(**overrides):
    cfg = {'token': _GOOD_TOKEN, 'ssid': 'IIR-AP', 'password': _SECRET}
    cfg.update(overrides)
    return cfg


def test_daemon_imports_without_http_dependencies():
    service = Path(__file__).resolve().parents[1]
    result = subprocess.run(
        [sys.executable, '-I', '-S', '-B', '-c',
         'import sys; sys.path[:0] = sys.argv[1:]; import app.__main__',
         str(service), str(service.parent)],
        cwd=service, capture_output=True, text=True, timeout=15,
    )
    assert result.returncode == 0, result.stderr


def test_verify_token_accepts_matching_token(monkeypatch):
    monkeypatch.setenv('IIR_ADMIN_TOKEN', _GOOD_TOKEN)
    assert verify_token(_GOOD_TOKEN) is True


def test_verify_token_compares_utf8_bytes_without_normalizing(monkeypatch):
    monkeypatch.setenv('IIR_ADMIN_TOKEN', '令牌é')
    assert verify_token('令牌é') is True
    assert verify_token('令牌e\u0301') is False
    assert verify_token('令牌é ') is False


def test_verify_token_rejects_mismatch(monkeypatch):
    monkeypatch.setenv('IIR_ADMIN_TOKEN', _GOOD_TOKEN)
    assert verify_token('wrong-token') is False


def test_verify_token_fails_closed_when_unconfigured(monkeypatch):
    monkeypatch.delenv('IIR_ADMIN_TOKEN', raising=False)
    monkeypatch.delenv('IIR_OTA_ADMIN_TOKEN', raising=False)
    assert verify_token(_GOOD_TOKEN) is False


def test_verify_token_rejects_empty_or_non_string(monkeypatch):
    monkeypatch.setenv('IIR_ADMIN_TOKEN', _GOOD_TOKEN)
    assert verify_token('') is False
    assert verify_token(None) is False
    assert verify_token(12345) is False


def test_verify_token_rejects_unencodable_token(monkeypatch):
    monkeypatch.setenv('IIR_ADMIN_TOKEN', _GOOD_TOKEN)
    assert verify_token('\ud800') is False


def test_verify_token_never_logs_secrets(monkeypatch, caplog):
    caplog.set_level(logging.DEBUG)
    monkeypatch.setenv('IIR_ADMIN_TOKEN', _GOOD_TOKEN)
    assert verify_token('candidate-secret') is False
    assert _GOOD_TOKEN not in caplog.text
    assert 'candidate-secret' not in caplog.text


def test_write_config_partial_fragment_is_buffered(tmp_path):
    server, provisioner = _make_server(tmp_path)
    with patch.object(server, 'notify') as notify:
        server._write_config(b'\x01{"token":"good-token","ssid":')
        notify.assert_not_called()
    assert provisioner.submitted == []


def test_write_config_unauthorized_token_never_submits(tmp_path):
    server, provisioner = _make_server(tmp_path)
    with patch.object(server, 'notify') as notify:
        server._write_config(_fragment(_valid_cfg(token='bad-token')))
    assert provisioner.submitted == []
    notify.assert_called_once()
    char_uuid, payload = notify.call_args.args
    assert char_uuid == CHAR_PROV_RESULT_UUID
    result = json.loads(payload)
    assert result['error'] == 'unauthorized'
    assert _SECRET not in payload.decode('utf-8')
    assert 'bad-token' not in payload.decode('utf-8')


def test_write_config_missing_token_is_unauthorized(tmp_path):
    server, provisioner = _make_server(tmp_path)
    cfg = {'ssid': 'IIR-AP', 'password': _SECRET}
    with patch.object(server, 'notify') as notify:
        server._write_config(_fragment(cfg))
    assert provisioner.submitted == []
    assert json.loads(notify.call_args.args[1])['error'] == 'unauthorized'


def test_write_config_valid_token_submits_config(tmp_path):
    server, provisioner = _make_server(tmp_path)
    cfg = _valid_cfg()
    with patch.object(server, 'notify') as notify:
        server._write_config(_fragment(cfg))
    assert provisioner.submitted == [cfg]
    notify.assert_not_called()


def test_write_config_reassembles_chunks_before_submit(tmp_path):
    server, provisioner = _make_server(tmp_path)
    raw = _fragment(_valid_cfg())
    body = raw[1:]
    split = len(body) // 2
    with patch.object(server, 'notify') as notify:
        server._write_config(b'\x01' + body[:split])
        server._write_config(b'\x00' + body[split:])
    assert provisioner.submitted == [_valid_cfg()]
    notify.assert_not_called()


def test_write_config_busy_submission_notifies_error(tmp_path):
    fake = _FakeProvisioner(result=(False, 'busy'))
    server, _ = _make_server(tmp_path, provisioner=fake)
    with patch.object(server, 'notify') as notify:
        server._write_config(_fragment(_valid_cfg()))
    assert json.loads(notify.call_args.args[1])['error'] == 'busy'


def test_write_config_invalid_json_notifies_error(tmp_path):
    server, provisioner = _make_server(tmp_path)
    with patch.object(server, 'notify') as notify:
        server._write_config(b'\x00not-a-json-object')
    assert provisioner.submitted == []
    assert json.loads(notify.call_args.args[1])['error'] == 'invalid_json'
    assert provisioner.snapshot()['state'] == 'failed'


def test_write_config_non_object_json_notifies_error(tmp_path):
    server, provisioner = _make_server(tmp_path)
    with patch.object(server, 'notify') as notify:
        server._write_config(b'\x00["not","an","object"]')
    assert provisioner.submitted == []
    assert json.loads(notify.call_args.args[1])['error'] == 'invalid_json'


def test_write_config_empty_fragment_notifies_error(tmp_path):
    server, provisioner = _make_server(tmp_path)
    with patch.object(server, 'notify') as notify:
        server._write_config(b'')
    assert provisioner.submitted == []
    assert json.loads(notify.call_args.args[1])['error'] == 'invalid_json'


def test_write_config_oversized_payload_notifies_error(tmp_path):
    server, provisioner = _make_server(tmp_path, max_payload=4)
    with patch.object(server, 'notify') as notify:
        server._write_config(b'\x00' + b'12345')
    assert provisioner.submitted == []
    assert json.loads(notify.call_args.args[1])['error'] == 'payload_too_large'
    assert provisioner.snapshot()['state'] == 'failed'


def test_write_config_passes_token_to_verifier(tmp_path):
    verifier = MagicMock(return_value=True)
    server, provisioner = _make_server(tmp_path, verify=verifier)
    server._write_config(_fragment(_valid_cfg()))
    verifier.assert_called_once_with(_GOOD_TOKEN)
    assert provisioner.submitted == [_valid_cfg()]


def test_write_config_never_logs_password_or_token(tmp_path, caplog):
    caplog.set_level(logging.DEBUG)
    server, _ = _make_server(tmp_path)
    server._write_config(_fragment(_valid_cfg()))
    assert _SECRET not in caplog.text
    assert _GOOD_TOKEN not in caplog.text


def test_main_exits_one_when_dbus_unavailable(caplog):
    caplog.set_level(logging.ERROR, logger='BLE.app.main')
    with patch('BLE.app.main.available', return_value=False):
        assert run_main() == 1
    assert 'BLE GATT unavailable' in caplog.text


def test_main_returns_one_when_gatt_start_fails(tmp_path):
    settings = Settings(prefs_path=tmp_path / 'prefs.json')
    fake_server = MagicMock()
    fake_server.start.side_effect = RuntimeError('register failed')
    with patch('BLE.app.main.available', return_value=True), \
         patch('BLE.app.main.Settings.from_env', return_value=settings), \
         patch('BLE.app.main.GattServer', return_value=fake_server), \
         patch('BLE.app.main.Provisioner', return_value=MagicMock()), \
         patch('BLE.app.main.threading.Event', return_value=MagicMock()), \
         patch('BLE.app.main.signal.signal'):
        assert run_main() == 1
    fake_server.stop.assert_called_once_with()


def test_main_starts_server_and_stops_on_signal(tmp_path):
    settings = Settings(prefs_path=tmp_path / 'prefs.json')
    fake_server = MagicMock()
    fake_provisioner = MagicMock()
    with patch('BLE.app.main.available', return_value=True), \
         patch('BLE.app.main.Settings.from_env', return_value=settings), \
         patch('BLE.app.main.GattServer', return_value=fake_server) as server_cls, \
         patch('BLE.app.main.Provisioner', return_value=fake_provisioner) as prov_cls, \
         patch('BLE.app.main.threading.Event', return_value=MagicMock()), \
         patch('BLE.app.main.signal.signal') as signal_cls:
        assert run_main() == 0

    fake_server.start.assert_called_once_with()
    fake_server.stop.assert_called_once_with()
    assert server_cls.call_args.args[0] is settings
    assert server_cls.call_args.args[1] is fake_provisioner
    assert prov_cls.call_args.args[0] == str(settings.prefs_path)

    on_change = prov_cls.call_args.kwargs['on_change']
    on_change({'state': 'connecting'})
    char_uuid, payload = fake_server.notify.call_args.args
    assert char_uuid == CHAR_PROV_RESULT_UUID
    assert json.loads(payload) == {'state': 'connecting'}
    assert signal_cls.call_count == 2


def test_package_entrypoint_exposes_main():
    from BLE.app import __main__ as entrypoint

    assert entrypoint.main is run_main
