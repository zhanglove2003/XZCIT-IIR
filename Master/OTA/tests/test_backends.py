"""Tests for host and model atomic update/rollback backends.
主机与模型原子更新/回滚后端测试。
"""
import hashlib
import io
import stat
import subprocess
import tarfile
from pathlib import Path

import pytest

from OTA.app.archive import ArchiveError, safe_extract_tar
from OTA.app.backends import HostUpdater, ModelUpdater
from .fakes import MockFlasherBackend


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _tar(path, files, links=None, hardlinks=None):
    path = Path(path)
    with tarfile.open(path, 'w:gz') as archive:
        for name, data in files.items():
            info = tarfile.TarInfo(name)
            info.size = len(data)
            info.mode = 0o755 if name.endswith('.sh') else 0o644
            archive.addfile(info, io.BytesIO(data))
        for name, target in (links or {}).items():
            info = tarfile.TarInfo(name)
            info.type = tarfile.SYMTYPE
            info.linkname = target
            info.mode = 0o777
            archive.addfile(info)
        for name, target in (hardlinks or {}).items():
            info = tarfile.TarInfo(name)
            info.type = tarfile.LNKTYPE
            info.linkname = target
            info.mode = 0o644
            archive.addfile(info)
    return path


def _host_bundle(tmp_path, name='host.tar.gz', health=True):
    files = {'Master/app.py': b'print("ok")\n'}
    if health:
        files['deploy/health.sh'] = b'#!/bin/sh\nexit 0\n'
    return _tar(tmp_path / name, files)


def _model_bundle(tmp_path, name='model.tar.gz', model=b'model-bytes',
                  labels=b'0 defect\n'):
    return _tar(tmp_path / name,
                {'defect.rknn': model, 'labels.txt': labels})


def test_host_updater_installs_tar_gz_directory_and_switches(tmp_path):
    """Install a .tar.gz into releases/<version> and switch current.
    将 .tar.gz 安装到 releases/<version> 并切换 current。
    """
    root = tmp_path / 'iir'
    bundle_a = _host_bundle(tmp_path, 'host-a.tar.gz')
    bundle_b = _host_bundle(tmp_path, 'host-b.tar.gz')
    restarts = []
    updater = HostUpdater(root, restart=lambda: restarts.append(1) or True,
                          health_check=lambda: True)
    result_a = updater.apply(bundle_a, version='1.2.0',
                             expected_sha256=_sha256(bundle_a))
    result_b = updater.apply(bundle_b, version='1.3.0',
                             expected_sha256=_sha256(bundle_b))
    assert result_a['success'] and result_b['success']
    assert (root / 'releases' / '1.2.0' / 'deploy' / 'health.sh').is_file()
    assert (root / 'current').resolve() == root / 'releases' / '1.3.0'
    assert (root / 'previous').resolve() == root / 'releases' / '1.2.0'
    assert len(restarts) == 2
    assert updater.rollback()['success']
    assert (root / 'current').resolve() == root / 'releases' / '1.2.0'


def test_host_updater_rejects_sha_mismatch_and_missing_entry(tmp_path):
    root = tmp_path / 'iir'
    bundle = _host_bundle(tmp_path)
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)
    with pytest.raises(ValueError, match='sha256 mismatch'):
        updater.apply(bundle, version='1.2.0', expected_sha256='0' * 64)
    missing = _host_bundle(tmp_path, 'missing.tar.gz', health=False)
    with pytest.raises(ValueError, match='deploy/health.sh'):
        updater.apply(missing, version='1.3.0')
    assert not (root / 'releases' / '1.3.0').exists()


@pytest.mark.parametrize('member', ['../escape.txt', '/tmp/absolute.txt'])
def test_host_updater_rejects_tar_slip_and_absolute_paths(tmp_path, member):
    root = tmp_path / 'iir'
    bundle = _tar(tmp_path / 'evil.tar.gz',
                  {'deploy/health.sh': b'ok', member: b'evil'})
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)
    with pytest.raises(ArchiveError):
        updater.apply(bundle, version='1.2.0')
    assert not (root / 'releases' / '.staging-1.2.0').exists()


def test_host_updater_rejects_escaping_symlink(tmp_path):
    root = tmp_path / 'iir'
    bundle = _tar(tmp_path / 'evil-link.tar.gz',
                  {'deploy/health.sh': b'ok'},
                  {'deploy/escape': '../../outside'})
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)
    with pytest.raises(ArchiveError, match='escapes package root'):
        updater.apply(bundle, version='1.2.0')
    assert not (tmp_path / 'outside').exists()


def test_safe_extract_rejects_absolute_symlink_target(tmp_path):
    """Reject a symlink whose target is absolute, not just a relative escape.
    拒绝目标为绝对路径的软链接，而不仅是相对路径越界。
    """
    bundle = _tar(tmp_path / 'absolute-link.tar.gz',
                  {'deploy/health.sh': b'ok'},
                  {'deploy/passwd': '/etc/passwd'})
    with pytest.raises(ArchiveError, match='absolute link target'):
        safe_extract_tar(bundle, tmp_path / 'out')
    assert not (tmp_path / 'out').exists()


def test_safe_extract_rejects_hardlinks(tmp_path):
    """Reject hard links because they can alias files outside the release.
    拒绝硬链接，因为硬链接可能指向发布目录以外的文件。
    """
    bundle = _tar(tmp_path / 'hardlink.tar.gz',
                  {'deploy/health.sh': b'ok'},
                  hardlinks={'deploy/alias': 'deploy/health.sh'})
    with pytest.raises(ArchiveError, match='hard links'):
        safe_extract_tar(bundle, tmp_path / 'out')
    assert not (tmp_path / 'out').exists()


def test_host_updater_rejects_non_tar_artifact_and_directory(tmp_path):
    """Host artifacts are files only; a directory is never accepted.
    主机产物只能是文件；目录一律不接受。
    """
    root = tmp_path / 'iir'
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)
    directory = tmp_path / 'release-dir'
    directory.mkdir()
    with pytest.raises(ValueError, match='not a directory'):
        updater.apply(directory, version='1.2.0')
    plain = tmp_path / 'release.bin'
    plain.write_bytes(b'not-a-tar')
    with pytest.raises(ValueError, match=r'\.tar\.gz'):
        updater.apply(plain, version='1.2.0')


def test_safe_extract_keeps_internal_symlinks_inside_root(tmp_path):
    bundle = _tar(tmp_path / 'links.tar.gz', {'deploy/health.sh': b'ok'},
                  {'deploy/health-link': 'health.sh'})
    target = safe_extract_tar(bundle, tmp_path / 'out')
    assert (target / 'deploy' / 'health-link').is_symlink()
    assert (target / 'deploy' / 'health-link').resolve() == (
        target / 'deploy' / 'health.sh').resolve()


def test_safe_extract_preserves_safe_executable_bits_and_strips_special_bits(tmp_path):
    """Preserve safe 0755 execute bits on scripts while stripping SUID/SGID/write bits.
    保留脚本的安全 0755 可执行位，同时剥离 SUID/SGID/粘滞位及组/其他写权限。
    """
    bundle = tmp_path / 'perms.tar.gz'
    entries = [
        ('deploy/health.sh', b'#!/bin/sh\nexit 0\n', 0o755),
        ('deploy/suid.sh', b'#!/bin/sh\nexit 0\n', 0o4777),
        ('deploy/readme.txt', b'ok\n', 0o644),
    ]
    with tarfile.open(bundle, 'w:gz') as archive:
        for name, data, mode in entries:
            info = tarfile.TarInfo(name)
            info.size = len(data)
            info.mode = mode
            archive.addfile(info, io.BytesIO(data))

    target = safe_extract_tar(bundle, tmp_path / 'out')
    assert stat.S_IMODE((target / 'deploy' / 'health.sh').stat().st_mode) == 0o755
    assert stat.S_IMODE((target / 'deploy' / 'suid.sh').stat().st_mode) == 0o755
    assert stat.S_IMODE((target / 'deploy' / 'readme.txt').stat().st_mode) == 0o644
    assert subprocess.run([str(target / 'deploy' / 'health.sh')], check=False).returncode == 0


def test_model_updater_installs_single_rknn_and_inherits_labels(tmp_path):
    root = tmp_path / 'iir'
    base = root / 'models' / 'base'
    base.mkdir(parents=True)
    (base / 'labels.txt').write_text('0 defect\n', encoding='utf-8')
    (root / 'models' / 'current').symlink_to(base)
    artifact = tmp_path / 'new_model.rknn'
    artifact.write_bytes(b'new-model')
    updater = ModelUpdater(root, restart=lambda: True, health_check=lambda: True)
    result = updater.apply(artifact, version='2.0.0',
                           expected_sha256=_sha256(artifact))
    assert result['success']
    installed = root / 'models' / '2.0.0'
    assert (installed / 'defect.rknn').read_bytes() == b'new-model'
    assert (installed / 'labels.txt').read_text() == '0 defect\n'
    assert (root / 'models' / 'current').resolve() == installed


def test_model_updater_single_rknn_accepts_explicit_labels(tmp_path):
    root = tmp_path / 'iir'
    artifact = tmp_path / 'model.rknn'
    artifact.write_bytes(b'model')
    labels = tmp_path / 'labels.txt'
    labels.write_text('0 defect\n', encoding='utf-8')
    updater = ModelUpdater(root, restart=lambda: True, health_check=lambda: True)
    assert updater.apply(artifact, version='2.0.0',
                         labels_file=labels)['success']
    assert (root / 'models' / '2.0.0' / 'labels.txt').read_text() == '0 defect\n'


def test_model_updater_installs_tar_gz_and_rolls_back(tmp_path):
    root = tmp_path / 'iir'
    first = _model_bundle(tmp_path, 'model-a.tar.gz', b'a', b'0 a\n')
    second = _model_bundle(tmp_path, 'model-b.tar.gz', b'b', b'0 b\n')
    updater = ModelUpdater(root, restart=lambda: True, health_check=lambda: True)
    assert updater.apply(first, version='2.0.0')['success']
    assert updater.apply(second, version='2.1.0')['success']
    assert (root / 'models' / 'current').resolve() == root / 'models' / '2.1.0'
    assert updater.rollback()['success']
    assert (root / 'models' / 'current').resolve() == root / 'models' / '2.0.0'


def test_model_updater_rejects_tar_slip_and_bad_bundle(tmp_path):
    root = tmp_path / 'iir'
    evil = _tar(tmp_path / 'evil.tar.gz',
                {'defect.rknn': b'x', 'labels.txt': b'0 x\n',
                 '../escape.txt': b'evil'})
    updater = ModelUpdater(root, restart=lambda: True, health_check=lambda: True)
    with pytest.raises(ArchiveError):
        updater.apply(evil, version='2.0.0')
    empty_labels = _model_bundle(tmp_path, 'bad.tar.gz', b'x', b'')
    with pytest.raises(ValueError, match='labels.txt'):
        updater.apply(empty_labels, version='2.1.0')
    missing_labels = _tar(tmp_path / 'nolabels.tar.gz', {'defect.rknn': b'x'})
    with pytest.raises(ValueError, match='labels.txt'):
        updater.apply(missing_labels, version='2.2.0')


def test_model_updater_rejects_directory_and_unknown_suffix(tmp_path):
    """Model artifacts are one file with a known suffix, never a directory.
    模型产物是单个已知后缀文件，绝不接受目录。
    """
    root = tmp_path / 'iir'
    updater = ModelUpdater(root, restart=lambda: True, health_check=lambda: True)
    directory = tmp_path / 'model-dir'
    directory.mkdir()
    with pytest.raises(ValueError, match='not a directory'):
        updater.apply(directory, version='2.0.0')
    unknown = tmp_path / 'model.bin'
    unknown.write_bytes(b'x')
    with pytest.raises(ValueError, match=r'\.rknn'):
        updater.apply(unknown, version='2.0.0')


def test_host_updater_first_install_failure_removes_current(tmp_path):
    """A failed first host install leaves no current symlink (fail closed).
    首次主机安装失败后不保留 current 软链接（失败关闭）。
    """
    root = tmp_path / 'iir'
    bundle = _host_bundle(tmp_path)
    root.mkdir()
    (root / 'previous').symlink_to(root / 'releases' / 'stale')
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: False)
    result = updater.apply(bundle, version='1.2.0')
    assert result == {
        'success': False, 'rolled_back': False, 'message': 'host update failed',
        'rollback': {'success': False, 'message': 'no previous release; current removed'},
    }
    assert not (root / 'current').is_symlink()
    assert not (root / 'current').exists()
    assert not (root / 'previous').is_symlink()


def test_model_updater_first_install_failure_removes_current(tmp_path):
    """A failed first model install leaves no current symlink (fail closed).
    首次模型安装失败后不保留 current 软链接（失败关闭）。
    """
    root = tmp_path / 'iir'
    bundle = _model_bundle(tmp_path)
    (root / 'models').mkdir(parents=True)
    (root / 'models' / 'previous').symlink_to(root / 'models' / 'stale')
    updater = ModelUpdater(root, restart=lambda: True, health_check=lambda: False)
    result = updater.apply(bundle, version='2.0.0')
    assert result == {
        'success': False, 'rolled_back': False, 'message': 'model update failed',
        'rollback': {'success': False, 'message': 'no previous model; current removed'},
    }
    assert not (root / 'models' / 'current').is_symlink()
    assert not (root / 'models' / 'current').exists()
    assert not (root / 'models' / 'previous').is_symlink()


def test_host_updater_rejects_a_regular_directory_as_current(tmp_path):
    """A stray real current directory is never silently replaced.
    误放的真实 current 目录绝不会被静默替换。
    """
    root = tmp_path / 'iir'
    (root / 'current').mkdir(parents=True)
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)
    with pytest.raises(ValueError, match='must be a symlink'):
        updater.apply(_host_bundle(tmp_path), version='1.2.0')
    assert (root / 'current').is_dir()


def test_model_updater_rejects_a_regular_directory_as_current(tmp_path):
    """A stray real models/current directory is never silently replaced.
    误放的真实 models/current 目录绝不会被静默替换。
    """
    root = tmp_path / 'iir'
    (root / 'models' / 'current').mkdir(parents=True)
    updater = ModelUpdater(root, restart=lambda: True, health_check=lambda: True)
    with pytest.raises(ValueError, match='must be a symlink'):
        updater.apply(_model_bundle(tmp_path), version='2.0.0')
    assert (root / 'models' / 'current').is_dir()


def test_mock_flasher_fails_at_injected_stage():
    """A mocked flasher failure is observable by the API/state machine.
    模拟刷写失败可被 API/状态机观察到。
    """
    backend = MockFlasherBackend(fail_at='FLASHING')
    try:
        backend.flash(Path('/tmp/fw.bin'), version='1.0.0', progress=lambda *_: None)
    except Exception as exc:
        assert 'FLASHING' in str(exc)
    else:
        raise AssertionError('expected flash failure')


@pytest.mark.parametrize(
    'updater_type,bundle,link_dir,message',
    [
        (HostUpdater, _host_bundle, '.', 'host update failed'),
        (ModelUpdater, _model_bundle, 'models', 'model update failed'),
    ],
)
@pytest.mark.parametrize('failed_check', ['restart', 'health'])
def test_failed_update_with_successful_recovery_is_not_success(
        tmp_path, updater_type, bundle, link_dir, message, failed_check):
    root = tmp_path / 'iir'
    current = root / link_dir / 'current'
    previous = current.with_name('previous')
    events = []

    def restart():
        version = current.resolve().name
        events.append(('restart', version))
        return failed_check != 'restart' or version == '1.2.0'

    def health_check():
        version = current.resolve().name
        events.append(('health', version))
        return failed_check != 'health' or version == '1.2.0'

    updater = updater_type(root, restart=restart, health_check=health_check)
    assert updater.apply(bundle(tmp_path, 'first.tar.gz'), version='1.2.0')['success']
    assert updater.apply(bundle(tmp_path, 'second.tar.gz'), version='1.3.0') == {
        'success': False, 'rolled_back': True, 'message': message,
        'rollback': {'success': True, 'version': '1.2.0'},
    }
    initial = [('restart', '1.2.0'), ('health', '1.2.0'), ('restart', '1.3.0')]
    if failed_check == 'health':
        initial.append(('health', '1.3.0'))
    assert events == [*initial, ('restart', '1.2.0'), ('health', '1.2.0')]
    assert current.resolve() == previous.resolve()


def test_host_apply_checks_health_when_restart_is_disabled(tmp_path):
    root = tmp_path / 'iir'
    checks = []

    def restart():
        pytest.fail('restart=False must skip the initial restart')

    def health_check():
        checks.append((root / 'current').resolve().name)
        return True

    updater = HostUpdater(root, restart=restart, health_check=health_check)
    assert updater.apply(_host_bundle(tmp_path), version='1.2.0', restart=False) == {
        'success': True, 'version': '1.2.0',
    }
    assert checks == ['1.2.0']


@pytest.mark.parametrize('updater_type', [HostUpdater, ModelUpdater])
def test_rollback_restart_failure_cannot_report_success(tmp_path, updater_type):
    root = tmp_path / 'iir'
    if updater_type is HostUpdater:
        first = _host_bundle(tmp_path, 'host-a.tar.gz')
        second = _host_bundle(tmp_path, 'host-b.tar.gz')
    else:
        first = _model_bundle(tmp_path, 'model-a.tar.gz', b'a', b'0 a\n')
        second = _model_bundle(tmp_path, 'model-b.tar.gz', b'b', b'0 b\n')
    updater = updater_type(root, restart=lambda: True, health_check=lambda: True)
    updater.apply(first, version='1.2.0')
    updater.apply(second, version='1.3.0')
    updater.restart = lambda: False
    assert updater.rollback()['success'] is False
