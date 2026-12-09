"""End-to-end file-to-directory install contract through the OTA API.
通过 OTA API 验证“文件 -> 目录”安装契约。

The test exercises the real HostUpdater/ModelUpdater with mock restart and
health checks. It proves the API hands each backend a file, SHA256 is verified
from the manifest, and both current symlinks point at immutable version
directories.
本测试用真实 HostUpdater/ModelUpdater 配合模拟重启与健康检查，证明 API 传给
后端的是文件、清单 SHA256 被校验，且 current 软链接指向不可变版本目录。
"""
import hashlib
import io
import json
import tarfile

from fastapi.testclient import TestClient

from OTA.app.backends import HostUpdater, ModelUpdater
from OTA.app.main import create_app
from OTA.app.settings import Settings
from .fakes import MockFlasherBackend
from .test_security_flow import HEADERS, TOKEN, safe_inputs


def _host_tar_bytes():
    """Build the inner host release archive as a file artifact.
    构造作为文件产物交付的主机内层发布包。
    """
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w:gz') as archive:
        data = b'#!/bin/sh\nexit 0\n'
        info = tarfile.TarInfo('deploy/health.sh')
        info.size = len(data)
        info.mode = 0o755
        archive.addfile(info, io.BytesIO(data))
    return buffer.getvalue()


def _release_package():
    """Build an outer OTA package with host and model file artifacts.
    构造包含主机与模型文件产物的外层 OTA 包。
    """
    master = _host_tar_bytes()
    model = b'MODEL-BYTES'
    labels = b'0 defect\n'
    files = {
        'master.tar.gz': master,
        'model.rknn': model,
        'labels.txt': labels,
    }
    manifest = {
        'schema_version': 1,
        'release_version': '1.2.0',
        'target': {
            'mcu': 'STM32F407VET6',
            'chassis_type': 'DIFF',
            'host_arch': 'aarch64',
        },
        'artifacts': {
            'master_bundle': {
                'path': 'master.tar.gz',
                'version': '1.2.0',
                'sha256': hashlib.sha256(master).hexdigest(),
                'size_bytes': len(master),
            },
            'rknn_model': {
                'path': 'model.rknn',
                'labels_path': 'labels.txt',
                'version': '2.0.0',
                'sha256': hashlib.sha256(model).hexdigest(),
                'size_bytes': len(model),
            },
        },
    }
    files['manifest.json'] = json.dumps(manifest).encode('utf-8')
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode='w:gz') as archive:
        for name, data in files.items():
            info = tarfile.TarInfo(name)
            info.size = len(data)
            info.mode = 0o755 if name.endswith('.sh') else 0o644
            archive.addfile(info, io.BytesIO(data))
    return buffer.getvalue()


def test_api_installs_host_and_model_files_into_version_directories(tmp_path):
    root = tmp_path / 'opt-iir'
    settings = Settings(
        admin_token=TOKEN,
        package_dir=tmp_path / 'packages',
        work_dir=tmp_path / 'work',
        root=root,
    )
    host = HostUpdater(root, restart=lambda: True, health_check=lambda: True)
    model = ModelUpdater(root, restart=lambda: True, health_check=lambda: True)
    app = create_app(
        settings,
        flasher=MockFlasherBackend(),
        host_updater=host,
        model_updater=model,
        interlock_provider=safe_inputs,
    )
    with TestClient(app, headers=HEADERS) as client:
        upload = client.post(
            '/api/ota/upload',
            files={'file': ('release.tar.gz', _release_package(),
                            'application/gzip')},
        )
        assert upload.status_code == 200, upload.text
        package_id = upload.json()['package_id']
        host_result = client.post(
            '/api/ota/apply',
            json={'package_id': package_id, 'scope': 'master'},
        )
        assert host_result.status_code == 200, host_result.text
        model_result = client.post(
            '/api/ota/apply',
            json={'package_id': package_id, 'scope': 'model'},
        )
        assert model_result.status_code == 200, model_result.text

    assert (root / 'releases' / '1.2.0' / 'deploy' / 'health.sh').is_file()
    assert (root / 'current').resolve() == root / 'releases' / '1.2.0'
    assert (root / 'models' / '2.0.0' / 'defect.rknn').read_bytes() == b'MODEL-BYTES'
    assert (root / 'models' / '2.0.0' / 'labels.txt').read_bytes() == b'0 defect\n'
    assert (root / 'models' / 'current').resolve() == root / 'models' / '2.0.0'


def test_api_accepts_host_scope_alias_for_master_bundle(tmp_path):
    root = tmp_path / 'opt-iir'
    settings = Settings(
        admin_token=TOKEN,
        package_dir=tmp_path / 'packages',
        work_dir=tmp_path / 'work',
        root=root,
    )
    host = HostUpdater(root, restart=lambda: True, health_check=lambda: True)
    model = ModelUpdater(root, restart=lambda: True, health_check=lambda: True)
    app = create_app(
        settings,
        flasher=MockFlasherBackend(),
        host_updater=host,
        model_updater=model,
        interlock_provider=safe_inputs,
    )
    with TestClient(app, headers=HEADERS) as client:
        upload = client.post(
            '/api/ota/upload',
            files={'file': ('release.tar.gz', _release_package(),
                            'application/gzip')},
        )
        assert upload.status_code == 200, upload.text
        package_id = upload.json()['package_id']
        host_result = client.post(
            '/api/ota/apply',
            json={'package_id': package_id, 'scope': 'host'},
        )
        assert host_result.status_code == 200, host_result.text
        assert host_result.json()['master']['version'] == '1.2.0'
    assert (root / 'current').resolve() == root / 'releases' / '1.2.0'
