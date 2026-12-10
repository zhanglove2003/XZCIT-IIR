"""Regression tests for the OTA package build script.
OTA 打包脚本回归测试。

These tests pin the contract between ``scripts/build_ota_package.py`` and the
device-side ``HostUpdater``: the inner ``master/xzcit_iir_master.tar.gz`` must be
a real gzip tar containing ``deploy/health.sh`` and install through the real
updater. They complement, and never weaken, the existing backend tests.
这些测试锁定 ``scripts/build_ota_package.py`` 与设备端 ``HostUpdater`` 之间的契约：
内层 ``master/xzcit_iir_master.tar.gz`` 必须是含 ``deploy/health.sh`` 的真 gzip tar
并能被真实更新器安装。它们补足既有后端测试，且不削弱任何断言。
"""

import hashlib
import json
import subprocess
import sys
import tarfile
from pathlib import Path

import pytest

from OTA.app.backends import HostUpdater
from OTA.app.manifest import load_package


BUILD_SCRIPT = Path(__file__).resolve().parents[3] / 'scripts/build_ota_package.py'


def run_builder(output, version, master_bundle, master_deploy_dir=None):
    command = [sys.executable, '-X', 'utf8', str(BUILD_SCRIPT), '--output', str(output),
               '--version', version, '--master-bundle', str(master_bundle)]
    if master_deploy_dir is not None:
        command.extend(['--master-deploy-dir', str(master_deploy_dir)])
    return subprocess.run(command, capture_output=True, text=True, encoding='utf-8')


def _raw_binary(tmp_path):
    binary = tmp_path / 'web_next'
    binary.write_bytes(b'\x7fELF raw build output')
    return binary


def _deploy_dir(tmp_path, *, health=True):
    deploy = tmp_path / 'deploy'
    deploy.mkdir()
    if health:
        (deploy / 'health.sh').write_text('#!/bin/sh\nexit 0\n', encoding='utf-8')
    (deploy / 'run-gateway.sh').write_text('#!/bin/sh\nexec web_next\n', encoding='utf-8')
    return deploy


def test_build_ota_package_wraps_raw_master_binary(tmp_path):
    """A raw binary plus deploy dir yields a valid inner gzip tar.
    裸二进制加 deploy 目录生成合法的内层 gzip tar 包。
    """
    binary = _raw_binary(tmp_path)
    deploy = _deploy_dir(tmp_path)
    output = tmp_path / 'ota.tar.gz'

    run_builder(output, '1.2.0', binary, deploy).check_returncode()

    assert output.is_file()
    with tarfile.open(output, 'r:gz') as outer:
        names = outer.getnames()
        assert 'manifest.json' in names
        assert 'master/xzcit_iir_master.tar.gz' in names
        inner_bytes = outer.extractfile('master/xzcit_iir_master.tar.gz').read()
        manifest = json.loads(
            outer.extractfile('manifest.json').read().decode('utf-8'))

    assert inner_bytes[:2] == b'\x1f\x8b'
    entry = manifest['artifacts']['master_bundle']
    assert entry['path'] == 'master/xzcit_iir_master.tar.gz'
    assert entry['sha256'] == hashlib.sha256(inner_bytes).hexdigest()
    assert entry['size_bytes'] == len(inner_bytes)

    inner_path = tmp_path / 'inner.tar.gz'
    inner_path.write_bytes(inner_bytes)
    with tarfile.open(inner_path, 'r:gz') as inner:
        inner_names = inner.getnames()
    assert 'deploy/health.sh' in inner_names
    assert 'Master/Web-Next/target/release/web_next' in inner_names


def test_build_ota_package_adopts_prebuilt_tar_gz(tmp_path):
    """A prebuilt gzip tar with the required entry is used as-is.
    预构建且含必需条目的 gzip tar 包被直接采用。
    """
    binary = _raw_binary(tmp_path)
    deploy = _deploy_dir(tmp_path)
    prebuilt = tmp_path / 'prebuilt.tar.gz'
    with tarfile.open(prebuilt, 'w:gz') as tar:
        tar.add(deploy, arcname='deploy')
        tar.add(binary, arcname='Master/Web-Next/target/release/web_next')
    expected = prebuilt.read_bytes()
    output = tmp_path / 'ota.tar.gz'

    run_builder(output, '1.3.0', prebuilt).check_returncode()

    with tarfile.open(output, 'r:gz') as outer:
        inner_bytes = outer.extractfile('master/xzcit_iir_master.tar.gz').read()
        manifest = json.loads(
            outer.extractfile('manifest.json').read().decode('utf-8'))
    assert inner_bytes == expected
    assert manifest['artifacts']['master_bundle']['sha256'] == \
        hashlib.sha256(expected).hexdigest()


def test_build_ota_package_rejects_raw_master_without_deploy_dir(tmp_path):
    """A raw binary without --master-deploy-dir must fail loudly.
    裸二进制且未提供 --master-deploy-dir 时必须显式失败。
    """
    binary = _raw_binary(tmp_path)
    output = tmp_path / 'ota.tar.gz'

    result = run_builder(output, '1.2.0', binary)
    assert result.returncode != 0
    assert 'ValueError: --master-bundle must be a gzip tar' in result.stderr
    assert not output.exists()


def test_build_ota_package_rejects_missing_health_entry(tmp_path):
    """A deploy dir without deploy/health.sh is rejected.
    缺少 deploy/health.sh 的 deploy 目录被拒绝。
    """
    tmp_path = tmp_path / '发布 样例'
    tmp_path.mkdir()
    binary = _raw_binary(tmp_path)
    deploy = _deploy_dir(tmp_path, health=False)
    output = tmp_path / 'ota.tar.gz'

    result = run_builder(output, '1.2.0', binary, deploy)
    assert result.returncode != 0
    assert 'FileNotFoundError: missing required deploy entry' in result.stderr
    assert '发布 样例' in result.stderr
    assert not output.exists()


def test_build_ota_package_rejects_prebuilt_without_health_entry(tmp_path):
    prebuilt = tmp_path / 'prebuilt.tar.gz'
    with tarfile.open(prebuilt, 'w:gz') as archive:
        archive.add(_deploy_dir(tmp_path, health=False), arcname='deploy')
    output = tmp_path / 'ota.tar.gz'

    result = run_builder(output, '1.2.0', prebuilt)

    assert result.returncode != 0
    assert 'ValueError: master bundle missing deploy/health.sh' in result.stderr
    assert not output.exists()


@pytest.mark.parametrize('prebuilt', [False, True], ids=['raw', 'prebuilt'])
def test_built_package_installs_through_real_host_updater(tmp_path, prebuilt):
    """The built package installs through the real HostUpdater.
    构建出的包可经真实 HostUpdater 完成安装。
    """
    binary = _raw_binary(tmp_path)
    deploy = _deploy_dir(tmp_path)
    output = tmp_path / 'ota.tar.gz'
    if prebuilt:
        bundle = tmp_path / 'master.tar.gz'
        with tarfile.open(bundle, 'w:gz') as archive:
            archive.add(deploy, arcname='deploy')
            archive.add(binary, arcname='Master/Web-Next/target/aarch64-unknown-linux-musl/release/web_next')
        run_builder(output, '2.0.0', bundle).check_returncode()
    else:
        run_builder(output, '2.0.0', binary, deploy).check_returncode()

    loaded = load_package(output, tmp_path / 'work' / 'extract')
    master_artifact = loaded.artifact_paths['master_bundle']
    expected_sha256 = loaded.manifest.artifacts['master_bundle'].sha256

    root = tmp_path / 'opt-iir'
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)
    result = updater.apply(
        master_artifact, version='2.0.0', expected_sha256=expected_sha256)

    assert result['success']
    assert (root / 'releases' / '2.0.0' / 'deploy' / 'health.sh').is_file()
    assert (root / 'current').resolve() == root / 'releases' / '2.0.0'
