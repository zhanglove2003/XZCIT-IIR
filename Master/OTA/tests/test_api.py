"""API tests for the OTA agent with mock backends.
使用 Mock 后端的 OTA 代理 API 测试。
"""

import hashlib
import io
import json
import tarfile
from pathlib import Path

from fastapi.testclient import TestClient

from .fakes import MockFlasherBackend, MockHostUpdater, MockModelUpdater
from OTA.app.main import create_app
from OTA.app.settings import Settings
from OTA.app.interlocks import InterlockInputs


ADMIN_HEADERS = {'Authorization': 'Bearer test-token'}


def _package_bytes(tmp_path: Path) -> bytes:
    root = tmp_path / 'pkg'
    root.mkdir()
    (root / 'firmware.bin').write_bytes(b'firmware-image')
    manifest = {
        'schema_version': 1,
        'release_version': '1.2.0',
        'target': {'mcu': 'STM32F407VET6', 'chassis_type': 'DIFF', 'host_arch': 'aarch64'},
        'artifacts': {
            'firmware': {
                'path': 'firmware.bin',
                'version': '1.2.0',
                'sha256': hashlib.sha256(b'firmware-image').hexdigest(),
                'size_bytes': len(b'firmware-image'),
            }
        },
    }
    (root / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w:gz') as tar:
        for item in root.iterdir():
            tar.add(item, arcname=item.name)
    return buffer.getvalue()


def test_status_upload_and_firmware_apply(tmp_path):
    """Status, package upload and mocked firmware apply complete.
    状态、包上传与模拟固件应用完成。
    """
    settings = Settings(admin_token='test-token', package_dir=tmp_path / 'packages', work_dir=tmp_path / 'work')
    app = create_app(settings, flasher=MockFlasherBackend(),
                     host_updater=MockHostUpdater(), model_updater=MockModelUpdater(),
                     interlock_provider=lambda: InterlockInputs(target_mcu=settings.target_mcu,
                        chassis_type=settings.chassis_type, host_arch=settings.host_arch),
                     version_verifier=lambda expected, after: expected)
    with TestClient(app, headers=ADMIN_HEADERS) as client:
        status = client.get('/api/ota/status')
        assert status.status_code == 200
        interlocks = status.json()['interlocks']
        assert [item['lock_id'] for item in interlocks] == [f'LOCK-{number}' for number in range(1, 6)]
        assert interlocks[-1] == {
            'lock_id': 'LOCK-5', 'name': 'version_echo', 'passed': True,
            'detail': 'checked after flashing',
        }
        upload = client.post('/api/ota/upload', files={
            'file': ('release.tar.gz', _package_bytes(tmp_path), 'application/gzip'),
        })
        assert upload.status_code == 200, upload.text
        package_id = upload.json()['package_id']
        applied = client.post('/api/ota/apply', json={'package_id': package_id, 'scope': 'firmware'})
        assert applied.status_code == 200, applied.text
        assert applied.json()['status'] == 'SUCCESS'


def test_apply_without_package_is_rejected(tmp_path):
    """Applying before uploading a package returns 404.
    未上传包就应用返回 404。
    """
    settings = Settings(admin_token='test-token', package_dir=tmp_path / 'packages', work_dir=tmp_path / 'work')
    app = create_app(settings, flasher=MockFlasherBackend())
    with TestClient(app, headers=ADMIN_HEADERS) as client:
        assert client.post('/api/ota/apply', json={'package_id': 'missing', 'scope': 'all'}).status_code == 404


def test_status_keeps_twenty_completed_jobs_in_order(tmp_path):
    settings = Settings(admin_token='test-token', package_dir=tmp_path / 'packages', work_dir=tmp_path / 'work')
    app = create_app(settings, flasher=MockFlasherBackend(),
                     host_updater=MockHostUpdater(), model_updater=MockModelUpdater(),
                     interlock_provider=lambda: InterlockInputs(target_mcu=settings.target_mcu,
                        chassis_type=settings.chassis_type, host_arch=settings.host_arch),
                     version_verifier=lambda expected, after: expected)
    with TestClient(app, headers=ADMIN_HEADERS) as client:
        upload = client.post('/api/ota/upload', files={'file': ('release.tar.gz', _package_bytes(tmp_path))})
        assert upload.status_code == 200, upload.text
        request = {'package_id': upload.json()['package_id'], 'scope': 'firmware'}
        completed = []
        for _ in range(21):
            response = client.post('/api/ota/apply', json=request)
            assert response.status_code == 200, response.text
            completed.append(response.json())
        rollback = client.post('/api/ota/rollback')
        assert rollback.status_code == 200, rollback.text
        completed.append(rollback.json())

        status = client.get('/api/ota/status')
        assert status.status_code == 200, status.text
        assert status.json()['history'] == completed[2:]
        assert status.json()['last_job'] == completed[-1]
        assert status.json()['stage'] == 'ROLLED_BACK'
        assert not status.json()['busy']
