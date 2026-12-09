"""Offline regression tests for authenticated, fail-closed OTA orchestration.
认证、失败关闭 OTA 编排的离线回归测试。
"""

import pytest
import hashlib
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from OTA.app.backends import FlashResult
from OTA.app.interlocks import InterlockInputs
from OTA.app.main import create_app
from OTA.app.settings import Settings
from .test_api import _package_bytes


TOKEN = 'offline-admin-token-with-32-characters'
HEADERS = {'Authorization': f'Bearer {TOKEN}'}


def safe_inputs():
    return InterlockInputs(
        vx_mps=0.0, vz_rad_s=0.0, nav_active=False, patrol_active=False,
        dock_active=False, sos_active=False, battery_pct=80.0, charging=False,
        target_mcu='STM32F407VET6', chassis_type='DIFF', host_arch='aarch64')


class Backend:
    def __init__(self, success=True, rolled_back=False):
        self.success = success
        self.rolled_back = rolled_back
        self.calls = []

    def flash(self, firmware, *, version, progress):
        self.calls.append('flash')
        return FlashResult(self.success, rolled_back=self.rolled_back)

    def apply(self, path, **kwargs):
        self.calls.append('apply')
        return {'success': self.success, 'rolled_back': self.rolled_back}

    def rollback(self):
        self.calls.append('rollback')
        return {'success': self.success}


def client_for(tmp_path, **overrides):
    settings = Settings(admin_token=TOKEN, package_dir=tmp_path/'packages', work_dir=tmp_path/'work')
    options = dict(flasher=Backend(), host_updater=Backend(), model_updater=Backend(),
                   interlock_provider=safe_inputs, version_verifier=lambda expected, after: expected)
    options.update(overrides)
    return TestClient(create_app(settings, **options))


@pytest.mark.parametrize('method,path', [('GET', '/api/ota/status'), ('POST', '/api/ota/upload'),
                                        ('POST', '/api/ota/apply'), ('POST', '/api/ota/rollback')])
def test_all_http_routes_require_admin(tmp_path, method, path):
    with client_for(tmp_path) as client:
        assert client.request(method, path).status_code == 401
        assert client.request(method, path, headers={'Authorization': 'Bearer invalid'}).status_code == 401


def test_flash_false_does_not_verify_or_report_success(tmp_path):
    backend = Backend(False)
    verified = []
    with client_for(tmp_path, flasher=backend, version_verifier=lambda *args: verified.append(args)) as client:
        package = client.post('/api/ota/upload', headers=HEADERS, files={'file': ('test.tar.gz', _package_bytes(tmp_path))}).json()
        response = client.post('/api/ota/apply', headers=HEADERS, json={'package_id': package['package_id'], 'scope': 'firmware'})
        assert response.status_code == 500
        assert response.json()['detail']['status'] == 'FAILED'
        assert not verified


@pytest.mark.parametrize('field,value', [('vx_mps', 0.1), ('sos_active', True), ('battery_pct', 20),
                                       ('nav_active', True), ('patrol_active', True), ('dock_active', True)])
def test_dangerous_telemetry_blocks_backend(tmp_path, field, value):
    inputs = safe_inputs()
    setattr(inputs, field, value)
    backend = Backend()
    with client_for(tmp_path, flasher=backend, interlock_provider=lambda: inputs) as client:
        package = client.post('/api/ota/upload', headers=HEADERS, files={'file': ('test.tar.gz', _package_bytes(tmp_path))}).json()
        response = client.post('/api/ota/apply', headers=HEADERS, json={'package_id': package['package_id'], 'scope': 'firmware'})
        assert response.status_code == 409
        assert backend.calls == []


def test_version_mismatch_has_distinct_failure(tmp_path):
    with client_for(tmp_path, version_verifier=lambda expected, after: 'wrong') as client:
        package = client.post('/api/ota/upload', headers=HEADERS, files={'file': ('test.tar.gz', _package_bytes(tmp_path))}).json()
        response = client.post('/api/ota/apply', headers=HEADERS, json={'package_id': package['package_id'], 'scope': 'firmware'})
        assert response.status_code == 500
        assert response.json()['detail']['status'] == 'FAILED_VERSION_VERIFY'
        status = client.get('/api/ota/status', headers=HEADERS)
        assert status.status_code == 200, status.text
        assert status.json()['last_job'] == response.json()['detail']


def test_unavailable_telemetry_blocks_apply(tmp_path):
    from OTA.app.telemetry import TelemetryError
    def unavailable():
        raise TelemetryError('state source unavailable')
    backend = Backend()
    with client_for(tmp_path, flasher=backend, interlock_provider=unavailable) as client:
        package = client.post('/api/ota/upload', headers=HEADERS, files={'file': ('test.tar.gz', _package_bytes(tmp_path))}).json()
        response = client.post('/api/ota/apply', headers=HEADERS, json={'package_id': package['package_id'], 'scope': 'firmware'})
        assert response.status_code == 503
        assert not backend.calls


def test_missing_admin_secret_rejects_startup(tmp_path):
    with pytest.raises(ValueError, match='IIR_OTA_ADMIN_TOKEN'):
        create_app(Settings(package_dir=tmp_path/'packages', work_dir=tmp_path/'work'))


def test_web_password_and_admin_token_authorize_ota(tmp_path):
    password = '/token'
    settings = Settings(admin_token=TOKEN, password_sha256=hashlib.sha256(password.encode()).hexdigest(),
                        package_dir=tmp_path/'packages', work_dir=tmp_path/'work')
    app = create_app(settings, interlock_provider=safe_inputs)
    with TestClient(app) as client:
        assert client.get('/api/ota/status', headers=HEADERS).status_code == 200
        assert client.get('/api/ota/status', headers={'Authorization': f'Bearer {password}'}).status_code == 200
        assert client.get('/api/ota/status', headers={'Authorization': 'Bearer wrong'}).status_code == 401
        with client.websocket_connect('/ws/ota/progress', headers={'Authorization': f'Bearer {password}'}) as ws:
            assert ws.receive_json()['t'] == 'ota_status'


def test_web_password_alone_authorizes_ota(tmp_path):
    password = 'web-password'
    settings = Settings(password_sha256=hashlib.sha256(password.encode()).hexdigest(),
                        package_dir=tmp_path/'packages', work_dir=tmp_path/'work')
    app = create_app(settings, interlock_provider=safe_inputs)
    with TestClient(app) as client:
        assert client.get('/api/ota/status', headers={'Authorization': f'Bearer {password}'}).status_code == 200
        assert client.get('/api/ota/status', headers={'Authorization': 'Bearer wrong'}).status_code == 401


@pytest.mark.parametrize('headers,code', [({}, 4401), ({'Authorization': 'Bearer invalid'}, 4401)])
def test_progress_socket_requires_admin(tmp_path, headers, code):
    with client_for(tmp_path) as client:
        with pytest.raises(WebSocketDisconnect) as failure:
            with client.websocket_connect('/ws/ota/progress', headers=headers):
                pytest.fail('unauthorized socket accepted')
        assert failure.value.code == code


def test_progress_socket_sends_initial_state_and_job_events(tmp_path):
    with client_for(tmp_path) as client:
        with client.websocket_connect('/ws/ota/progress', headers=HEADERS) as ws:
            assert ws.receive_json() == {'t': 'ota_status', 'stage': 'IDLE', 'percent': 0, 'busy': False}
            package = client.post('/api/ota/upload', headers=HEADERS,
                                  files={'file': ('test.tar.gz', _package_bytes(tmp_path))}).json()
            response = client.post('/api/ota/apply', headers=HEADERS,
                                   json={'package_id': package['package_id'], 'scope': 'firmware'})
            assert response.status_code == 200, response.text
            assert ws.receive_json() == {'t': 'ota_progress', 'stage': 'PRECHECK', 'percent': 0}
            assert ws.receive_json() == {'t': 'ota_progress', 'stage': 'DONE', 'percent': 100,
                                         'job': response.json()}


def test_settings_prefers_iir_admin_token_with_ota_fallback(monkeypatch):
    """Settings read IIR_ADMIN_TOKEN first and fall back to IIR_OTA_ADMIN_TOKEN.
    配置优先读取 IIR_ADMIN_TOKEN，未设置时回退读取 IIR_OTA_ADMIN_TOKEN。
    """
    monkeypatch.delenv('IIR_ADMIN_TOKEN', raising=False)
    monkeypatch.setenv('IIR_OTA_ADMIN_TOKEN', 'ota-fallback-token')
    assert Settings.from_env().admin_token == 'ota-fallback-token'

    monkeypatch.setenv('IIR_ADMIN_TOKEN', 'unified-admin-token')
    assert Settings.from_env().admin_token == 'unified-admin-token'


def test_version_timeout_cannot_complete_job(tmp_path):
    from OTA.app.runtime import VersionVerificationError
    def timeout(expected, after):
        raise VersionVerificationError('firmware version verification timeout')
    with client_for(tmp_path, version_verifier=timeout) as client:
        package = client.post('/api/ota/upload', headers=HEADERS, files={'file': ('test.tar.gz', _package_bytes(tmp_path))}).json()
        response = client.post('/api/ota/apply', headers=HEADERS, json={'package_id': package['package_id'], 'scope': 'firmware'})
        assert response.status_code == 500
        assert response.json()['detail']['status'] == 'FAILED_VERSION_VERIFY'
        assert 'timeout' in response.json()['detail']['message']


def test_manifest_firmware_version_not_release_version_is_verified(tmp_path):
    import io
    import json
    import tarfile
    original = _package_bytes(tmp_path)
    buffer = io.BytesIO()
    with tarfile.open(fileobj=io.BytesIO(original), mode='r:gz') as source:
        with tarfile.open(fileobj=buffer, mode='w:gz') as target:
            for member in source:
                data = source.extractfile(member).read()
                if member.name == 'manifest.json':
                    manifest = json.loads(data)
                    manifest['release_version'] = '9.0.0'
                    data = json.dumps(manifest).encode()
                member.size = len(data)
                target.addfile(member, io.BytesIO(data))
    versions = []
    def verify(expected, after):
        versions.append(expected)
        return expected
    with client_for(tmp_path, version_verifier=verify) as client:
        upload = client.post('/api/ota/upload', headers=HEADERS, files={'file': ('test.tar.gz', buffer.getvalue())})
        applied = client.post('/api/ota/apply', headers=HEADERS, json={'package_id': upload.json()['package_id'], 'scope': 'firmware'})
        assert applied.status_code == 200
        assert versions == ['1.2.0']
