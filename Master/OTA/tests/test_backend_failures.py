"""Reject unsuccessful host and model backend results.
拒绝主机和模型后端的失败结果。
"""

import hashlib
import io
import json
import tarfile

import pytest

from .test_security_flow import Backend, HEADERS, client_for, safe_inputs


def package_bytes():
    artifacts = {'master_bundle': b'master', 'rknn_model': b'model'}
    manifest = {
        'schema_version': 1, 'release_version': '1.2.0',
        'target': {'mcu': 'STM32F407VET6', 'chassis_type': 'DIFF', 'host_arch': 'aarch64'},
        'artifacts': {
            name: {'path': name, 'version': '1.2.0', 'sha256': hashlib.sha256(data).hexdigest(),
                   'size_bytes': len(data)}
            for name, data in artifacts.items()
        },
    }
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w:gz') as archive:
        for name, data in {'manifest.json': json.dumps(manifest).encode(), **artifacts}.items():
            info = tarfile.TarInfo(name)
            info.size = len(data)
            archive.addfile(info, io.BytesIO(data))
    return buffer.getvalue()


@pytest.mark.parametrize('scope,backend_arg', [('master', 'host_updater'), ('model', 'model_updater')])
@pytest.mark.parametrize('rolled_back,expected', [(False, 'FAILED'), (True, 'ROLLED_BACK')])
def test_apply_false_cannot_succeed(tmp_path, scope, backend_arg, rolled_back, expected):
    backend = Backend(success=False, rolled_back=rolled_back)
    with client_for(tmp_path, **{backend_arg: backend}) as client:
        upload = client.post('/api/ota/upload', headers=HEADERS,
                             files={'file': ('release.tar.gz', package_bytes())})
        assert upload.status_code == 200, upload.text
        response = client.post('/api/ota/apply', headers=HEADERS,
                               json={'package_id': upload.json()['package_id'], 'scope': scope})
        assert response.status_code == 500
        assert response.json()['detail']['status'] == expected
        assert backend.calls == ['apply']


@pytest.mark.parametrize('backend_arg', ['host_updater', 'model_updater'])
def test_rollback_false_cannot_succeed(tmp_path, backend_arg):
    backend = Backend(success=False)
    with client_for(tmp_path, **{backend_arg: backend}) as client:
        response = client.post('/api/ota/rollback', headers=HEADERS)
        assert response.status_code == 500
        assert response.json()['detail']['status'] == 'FAILED'
        assert backend.calls == ['rollback']


def test_successful_rollback_is_not_upgrade_success(tmp_path):
    with client_for(tmp_path) as client:
        response = client.post('/api/ota/rollback', headers=HEADERS)
        assert response.status_code == 200
        assert response.json()['status'] == 'ROLLED_BACK'


@pytest.mark.parametrize('field,value', [
    ('vx_mps', 0.01), ('vz_rad_s', -0.02), ('nav_active', True),
    ('patrol_active', True), ('dock_active', True), ('sos_active', True),
    ('battery_pct', 29.9),
])
def test_vehicle_interlock_blocks_both_rollback_backends(tmp_path, field, value):
    inputs = safe_inputs()
    setattr(inputs, field, value)
    host, model = Backend(), Backend()
    with client_for(tmp_path, host_updater=host, model_updater=model,
                    interlock_provider=lambda: inputs) as client:
        response = client.post('/api/ota/rollback', headers=HEADERS)
        assert response.status_code == 409
        assert response.json()['detail'] == 'OTA_INTERLOCK_BLOCKED'
        assert host.calls == model.calls == []
