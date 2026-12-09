"""Exercise OTA package changes during concurrent requests.
验证并发请求期间 OTA 升级包的变化。
"""

import asyncio
import io
import tarfile
from concurrent.futures import CancelledError, ThreadPoolExecutor
from pathlib import Path
from threading import Event

import pytest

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


def test_archive_write_failure_releases_upload_and_keeps_active_package(tmp_path, monkeypatch):
    data = _package_bytes(tmp_path)
    with client_for(tmp_path) as client:
        initial = client.post('/api/ota/upload', headers=HEADERS,
                              files={'file': ('initial.tar.gz', data)})
        assert initial.status_code == 200, initial.text

        def fail_copy(_source, _target):
            raise OSError('archive write failed')

        with monkeypatch.context() as patch:
            patch.setattr(ota_main.shutil, 'copyfileobj', fail_copy)
            with pytest.raises(OSError, match='archive write failed'):
                client.post('/api/ota/upload', headers=HEADERS,
                            files={'file': ('failed.tar.gz', data)})

        status = client.get('/api/ota/status', headers=HEADERS)
        assert status.status_code == 200, status.text
        assert status.json()['busy'] is False
        applied = client.post('/api/ota/apply', headers=HEADERS,
                              json={'package_id': initial.json()['package_id'], 'scope': 'firmware'})
        assert applied.status_code == 200, applied.text


@pytest.mark.parametrize('paused_phase', ['archive copy', 'package verification'])
def test_upload_precheck_blocks_other_mutations(tmp_path, monkeypatch, paused_phase):
    entered = Event()
    release = Event()
    data = _package_bytes(tmp_path)
    backend = Backend()

    with client_for(tmp_path, flasher=backend, host_updater=backend, model_updater=backend) as client:
        initial = client.post('/api/ota/upload', headers=HEADERS,
                              files={'file': ('initial.tar.gz', data)})
        assert initial.status_code == 200
        package_id = initial.json()['package_id']

        if paused_phase == 'archive copy':
            original_copy = ota_main.shutil.copyfileobj

            def blocked_copy(source, target, *args, **kwargs):
                name = getattr(target, 'name', None)
                if isinstance(name, str) and Path(name).parent == tmp_path / 'packages':
                    entered.set()
                    assert release.wait(10), 'archive copy was not released'
                return original_copy(source, target, *args, **kwargs)

            monkeypatch.setattr(ota_main.shutil, 'copyfileobj', blocked_copy)
        else:
            original_load = ota_main.load_package

            def blocked_load(archive, work):
                entered.set()
                assert release.wait(10), 'package verification was not released'
                return original_load(archive, work)

            monkeypatch.setattr(ota_main, 'load_package', blocked_load)
        with ThreadPoolExecutor(max_workers=2) as executor:
            pending = executor.submit(client.post, '/api/ota/upload', headers=HEADERS,
                                      files={'file': ('pending.tar.gz', data)})
            try:
                assert entered.wait(5), f'upload did not enter {paused_phase}'
                status = executor.submit(client.get, '/api/ota/status', headers=HEADERS).result(timeout=3)
                assert status.status_code == 200, status.text
                assert status.json()['busy'] is True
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


@pytest.mark.parametrize('interrupt', ['broadcast failure', 'request cancellation'])
def test_interrupted_precheck_leaves_previous_job_and_allows_retry(tmp_path, monkeypatch, interrupt):
    backend = Backend()
    with client_for(tmp_path, flasher=backend) as client:
        upload = client.post('/api/ota/upload', headers=HEADERS,
                             files={'file': ('release.tar.gz', _package_bytes(tmp_path))})
        assert upload.status_code == 200, upload.text
        request = {'package_id': upload.json()['package_id'], 'scope': 'firmware'}
        applied = client.post('/api/ota/apply', headers=HEADERS, json=request)
        assert applied.status_code == 200, applied.text
        before = client.get('/api/ota/status', headers=HEADERS).json()
        assert before['stage'] == 'DONE'

        async def interrupt_broadcast(_manager, payload):
            assert payload == {'t': 'ota_progress', 'stage': 'PRECHECK', 'percent': 0}
            if interrupt == 'request cancellation':
                asyncio.current_task().cancel()
                await asyncio.sleep(0)
            raise RuntimeError('progress broadcast failed')

        expected = (asyncio.CancelledError, CancelledError) if interrupt == 'request cancellation' else RuntimeError
        with monkeypatch.context() as patch:
            patch.setattr(ota_main.WebSocketBroadcast, 'broadcast', interrupt_broadcast)
            with pytest.raises(expected):
                client.post('/api/ota/apply', headers=HEADERS, json=request)

        assert backend.calls == ['flash']
        assert client.get('/api/ota/status', headers=HEADERS).json() == before
        retry = client.post('/api/ota/apply', headers=HEADERS, json=request)
        assert retry.status_code == 200, retry.text
        assert backend.calls == ['flash', 'flash']
