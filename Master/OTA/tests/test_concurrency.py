"""Exercise OTA package changes during concurrent requests.
验证并发请求期间 OTA 升级包的变化。
"""

import io
import tarfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Event

import OTA.app.main as ota_main
from .test_api import _package_bytes
from .test_security_flow import Backend, HEADERS, client_for, safe_inputs


def test_apply_does_not_attach_manifest_to_provider_snapshot(tmp_path):
    inputs = safe_inputs()
    with client_for(tmp_path, interlock_provider=lambda: inputs) as client:
        upload = client.post('/api/ota/upload', headers=HEADERS,
                             files={'file': ('release.tar.gz', _package_bytes(tmp_path))})
        assert upload.status_code == 200, upload.text
        applied = client.post('/api/ota/apply', headers=HEADERS,
                              json={'package_id': upload.json()['package_id'], 'scope': 'firmware'})
        assert applied.status_code == 200, applied.text

        status = client.get('/api/ota/status', headers=HEADERS)
        assert status.status_code == 200, status.text
        manifest_check = next(lock for lock in status.json()['interlocks'] if lock['lock_id'] == 'LOCK-4')
        assert not manifest_check['passed']
        assert inputs.manifest_target is None


def test_only_verified_upload_replaces_the_active_package(tmp_path):
    data = _package_bytes(tmp_path)
    empty = io.BytesIO()
    with tarfile.open(fileobj=empty, mode='w:gz'):
        pass

    backend = Backend()
    with client_for(tmp_path, flasher=backend) as client:
        initial = client.post('/api/ota/upload', headers=HEADERS,
                              files={'file': ('initial.tar.gz', data)})
        assert initial.status_code == 200, initial.text
        initial_id = initial.json()['package_id']
        initial_file = Path(initial.json()['artifacts']['firmware']['path'])

        failed = client.post('/api/ota/upload', headers=HEADERS,
                             files={'file': ('invalid.tar.gz', empty.getvalue())})
        assert failed.status_code == 400
        assert failed.json()['detail'] == 'manifest.json is missing at package root'
        assert initial_file.read_bytes() == b'firmware-image'
        still_active = client.post('/api/ota/apply', headers=HEADERS,
                                   json={'package_id': initial_id, 'scope': 'firmware'})
        assert still_active.status_code == 200, still_active.text

        replacement = client.post('/api/ota/upload', headers=HEADERS,
                                  files={'file': ('replacement.tar.gz', data)})
        assert replacement.status_code == 200, replacement.text
        replacement_id = replacement.json()['package_id']
        assert replacement_id != initial_id
        assert not initial_file.parent.exists()
        replacement_file = Path(replacement.json()['artifacts']['firmware']['path'])
        assert replacement_file.read_bytes() == b'firmware-image'

        obsolete = client.post('/api/ota/apply', headers=HEADERS,
                                json={'package_id': initial_id, 'scope': 'firmware'})
        assert obsolete.status_code == 404
        applied = client.post('/api/ota/apply', headers=HEADERS,
                               json={'package_id': replacement_id, 'scope': 'firmware'})
        assert applied.status_code == 200, applied.text
        assert backend.calls == ['flash', 'flash']


def test_upload_precheck_blocks_other_mutations(tmp_path, monkeypatch):
    entered = Event()
    release = Event()
    original_load = ota_main.load_package
    data = _package_bytes(tmp_path)
    backend = Backend()

    with client_for(tmp_path, flasher=backend) as client:
        initial = client.post('/api/ota/upload', headers=HEADERS,
                              files={'file': ('initial.tar.gz', data)})
        assert initial.status_code == 200
        package_id = initial.json()['package_id']

        def blocked_load(archive, work):
            entered.set()
            assert release.wait(5), 'upload was not released'
            return original_load(archive, work)

        monkeypatch.setattr(ota_main, 'load_package', blocked_load)
        with ThreadPoolExecutor(max_workers=1) as executor:
            pending = executor.submit(client.post, '/api/ota/upload', headers=HEADERS,
                                      files={'file': ('pending.tar.gz', data)})
            try:
                assert entered.wait(5), 'upload did not enter package precheck'
                other_upload = client.post('/api/ota/upload', headers=HEADERS,
                                           files={'file': ('other.tar.gz', data)})
                apply = client.post('/api/ota/apply', headers=HEADERS,
                                    json={'package_id': package_id, 'scope': 'firmware'})
                rollback = client.post('/api/ota/rollback', headers=HEADERS)
                assert [other_upload.status_code, apply.status_code, rollback.status_code] == [409, 409, 409]
                assert backend.calls == []
            finally:
                release.set()
            assert pending.result(timeout=5).status_code == 200


def test_package_replacement_during_telemetry_blocks_apply(tmp_path):
    entered = Event()
    release = Event()
    backend = Backend()
    data = _package_bytes(tmp_path)

    def blocked_provider():
        entered.set()
        assert release.wait(5), 'telemetry was not released'
        return safe_inputs()

    with client_for(tmp_path, flasher=backend, interlock_provider=blocked_provider) as client:
        initial = client.post('/api/ota/upload', headers=HEADERS,
                              files={'file': ('initial.tar.gz', data)})
        assert initial.status_code == 200
        package_id = initial.json()['package_id']
        with ThreadPoolExecutor(max_workers=1) as executor:
            pending = executor.submit(client.post, '/api/ota/apply', headers=HEADERS,
                                      json={'package_id': package_id, 'scope': 'firmware'})
            try:
                assert entered.wait(5), 'apply did not enter telemetry precheck'
                replacement = client.post('/api/ota/upload', headers=HEADERS,
                                          files={'file': ('replacement.tar.gz', data)})
                assert replacement.status_code == 200
                assert replacement.json()['package_id'] != package_id
            finally:
                release.set()
            response = pending.result(timeout=5)
            assert response.status_code == 409
            assert response.json()['detail'] == 'package changed during precheck; upload again'
            assert backend.calls == []
