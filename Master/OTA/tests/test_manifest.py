"""Tests for safe OTA archive parsing and manifest verification.
安全 OTA 归档解析与 manifest 校验测试。
"""

import hashlib
import io
import json
import tarfile
from pathlib import Path

import pytest

from OTA.app.manifest import PackageError, extract_package, load_package


def _make_package(tmp_path: Path, *, include: bool = True) -> Path:
    root = tmp_path / 'package'
    root.mkdir()
    artifact = root / 'firmware.bin'
    payload = b'IIR-OTA-FIRMWARE'
    artifact.write_bytes(payload)
    manifest = {
        'schema_version': 1,
        'release_version': '1.2.0',
        'created_at': '2026-11-26T12:00:00Z',
        'target': {'mcu': 'STM32F407VET6', 'chassis_type': 'DIFF', 'host_arch': 'aarch64'},
        'artifacts': {
            'firmware': {
                'path': 'firmware.bin',
                'version': '1.2.0',
                'sha256': hashlib.sha256(payload).hexdigest(),
                'size_bytes': len(payload),
            }
        },
    }
    (root / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
    archive = tmp_path / 'release.tar.gz'
    with tarfile.open(archive, 'w:gz') as tar:
        for item in root.iterdir():
            tar.add(item, arcname=item.name)
    if not include:
        archive.write_bytes(b'not a tar')
    return archive


def test_load_package_verifies_sha_and_size(tmp_path):
    """A valid package is extracted and its artifact hash matches.
    合法包被解压且产物哈希匹配。
    """
    package = load_package(_make_package(tmp_path), tmp_path / 'work')
    assert package.manifest.release_version == '1.2.0'
    assert package.artifact_paths['firmware'].read_bytes() == b'IIR-OTA-FIRMWARE'


def test_load_package_exposes_verified_model_labels(tmp_path):
    """Model labels in the outer package are exposed for single-file install.
    外层包中的模型标签会提供给单文件安装使用。
    """
    root = tmp_path / 'package'
    root.mkdir()
    model = root / 'defect.rknn'
    model.write_bytes(b'MODEL')
    labels = root / 'labels.txt'
    labels.write_text('0 defect\n', encoding='utf-8')
    manifest = {
        'schema_version': 1,
        'release_version': '1.2.0',
        'target': {'mcu': 'STM32F407VET6', 'chassis_type': 'DIFF', 'host_arch': 'aarch64'},
        'artifacts': {
            'rknn_model': {
                'path': 'defect.rknn',
                'labels_path': 'labels.txt',
                'version': '1.2.0',
                'sha256': hashlib.sha256(b'MODEL').hexdigest(),
                'size_bytes': 5,
            }
        },
    }
    (root / 'manifest.json').write_text(json.dumps(manifest), encoding='utf-8')
    archive = tmp_path / 'release.tar.gz'
    with tarfile.open(archive, 'w:gz') as tar:
        for item in root.iterdir():
            tar.add(item, arcname=item.name)
    loaded = load_package(archive, tmp_path / 'work')
    assert loaded.label_paths['rknn_model'].read_text() == '0 defect\n'


def test_load_package_rejects_traversal_member(tmp_path):
    """Reject a tar member containing `..` before writing it.
    在写入前拒绝包含 `..` 的 tar 成员。
    """
    archive = tmp_path / 'evil.tar.gz'
    with tarfile.open(archive, 'w:gz') as tar:
        info = tarfile.TarInfo('../escape.txt')
        info.size = 1
        tar.addfile(info, io.BytesIO(b'x'))
    with pytest.raises(PackageError):
        load_package(archive, tmp_path / 'work')


def test_load_package_rejects_corrupt_archive(tmp_path):
    """Reject a non-tar upload cleanly.
    干净拒绝非 tar 上传。
    """
    with pytest.raises((PackageError, tarfile.TarError)):
        load_package(_make_package(tmp_path, include=False), tmp_path / 'work')


def test_extract_package_discards_partial_work_on_unsupported_entry(tmp_path):
    archive = tmp_path / 'package.tar.gz'
    with tarfile.open(archive, 'w:gz') as tar:
        info = tarfile.TarInfo('first.bin')
        info.size = 1
        tar.addfile(info, io.BytesIO(b'a'))
        directory_link = tarfile.TarInfo('alias')
        directory_link.type = tarfile.SYMTYPE
        directory_link.linkname = 'first.bin'
        tar.addfile(directory_link)

    work = tmp_path / 'work'
    with pytest.raises(PackageError, match='links are not allowed in OTA packages'):
        extract_package(archive, work)
    assert not work.exists()


def test_extract_package_does_not_adopt_installed_file_modes(tmp_path):
    archive = tmp_path / 'package.tar.gz'
    with tarfile.open(archive, 'w:gz') as tar:
        payload = b'stable payload'
        info = tarfile.TarInfo('payload.bin')
        info.size = len(payload)
        info.mode = 0o755
        tar.addfile(info, io.BytesIO(payload))
    target = extract_package(archive, tmp_path / 'work')
    assert (target / 'payload.bin').read_bytes() == payload
    assert not (target / 'payload.bin').stat().st_mode & 0o111
