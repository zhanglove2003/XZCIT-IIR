"""Tests for host and model atomic update/rollback backends.
主机与模型原子更新/回滚后端测试。
"""
import hashlib
import io
import json
import stat
import subprocess
import sys
import tarfile
from pathlib import Path

import pytest

from OTA.app.archive import ArchiveError, safe_extract_tar
from OTA.app.backends import HostUpdater, ModelUpdater
from .fakes import MockFlasherBackend


ROOT = Path(__file__).resolve().parents[3]
ASSET_CLI = ROOT / 'Master/ROS/nav2/nav2_asset_paths.py'

_LOCALIZATION_PARAMS = 'Master/ROS/config/localization_params.yaml'
_NAV2_PARAMS = 'Master/ROS/nav2/nav2_params_20261120.yaml'


def _resolve(root, name):
    """Resolve one nav asset for ``root`` with the real resolver CLI.
    用真实解析器 CLI 解析 current 树里的某个资产。
    """
    relative = _LOCALIZATION_PARAMS if name == 'map_yaml' else _NAV2_PARAMS
    params = root / 'current' / relative
    result = subprocess.run(
        [sys.executable, str(ASSET_CLI), '--name', name, '--params', str(params),
         '--base-dir', str(root)],
        capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    return result.stdout.strip()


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


def _params_bundle(tmp_path, name, *, site_assets=None, keepout_missing=False):
    """Host bundle carrying Nav2 params, optionally recording site absolute paths.
    构造带 Nav2 params 的主机包，可把四个字段改写成站点绝对路径。

    ``site_assets`` 给出四个站点的绝对路径（键同 ``_SITE_ASSETS``），文件由本函数
    创建；``keepout_missing=True`` 时故意不创建掩膜文件，模拟站点掩膜已丢失。
    """
    site_assets = dict(site_assets or {})
    loc_default = ('"Master/ROS/config/maps/c50c-field-20261120/'
                   'c50c-field-20261120.yaml"')
    keepout_default = ('"Master/ROS/config/maps/c50c-field-20261120/'
                       'c50c-field-20261120_keepout.yaml"')
    pose_default = '"Master/ROS/nav2/bt_navigate_to_pose_no_spin_backup.xml"'
    through_default = ('"Master/ROS/nav2/bt_navigate_through_poses_no_spin_backup.xml"')
    loc = 'map_server:\n  ros__parameters:\n    yaml_filename: '
    loc += site_assets.get('map_yaml', loc_default) + '\n'
    nav2 = ('filter_mask_server:\n  ros__parameters:\n    yaml_filename: '
            + site_assets.get('keepout_yaml', keepout_default) + '\n'
            'bt_navigator:\n  ros__parameters:\n'
            '    default_nav_to_pose_bt_xml: '
            + site_assets.get('bt_to_pose_xml', pose_default) + '\n'
            '    default_nav_through_poses_bt_xml: '
            + site_assets.get('bt_through_poses_xml', through_default) + '\n')
    for key, value in site_assets.items():
        if keepout_missing and key == 'keepout_yaml':
            continue
        Path(value).write_bytes(b'asset\n')
    files = {
        'deploy/health.sh': b'#!/bin/sh\nexit 0\n',
        'Master/ROS/config/localization_params.yaml': loc.encode('utf-8'),
        'Master/ROS/nav2/nav2_params_20261120.yaml': nav2.encode('utf-8'),
    }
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


def _site_assets(tmp_path):
    base = tmp_path / 'site'
    base.mkdir()
    assets = {name: str(base / filename) for name, filename in (
        ('map_yaml', 'site_map.yaml'),
        ('keepout_yaml', 'site_keepout.yaml'),
        ('bt_to_pose_xml', 'site_bt_pose.xml'),
        ('bt_through_poses_xml', 'site_bt_through.xml'),
    )}
    for value in assets.values():
        Path(value).write_bytes(b'asset\n')
    return assets


def _seed_site_release(root, assets=None, version='1.2.0'):
    """Pretend the board already runs ``version``, with or without site paths.
    模拟板端已在运行 ``version``：给出 ``assets`` 时其 params 是站点绝对路径，
    否则是仓库内相对路径（出厂状态）。
    """
    assets = dict(assets or {})
    tree = root / 'releases' / version
    (tree / 'Master/ROS/config').mkdir(parents=True)
    (tree / 'Master/ROS/nav2').mkdir(parents=True)
    (tree / 'deploy').mkdir(parents=True)
    (tree / 'deploy/health.sh').write_text('#!/bin/sh\nexit 0\n', encoding='utf-8')
    (tree / 'Master/ROS/config/localization_params.yaml').write_text(
        'map_server:\n  ros__parameters:\n    yaml_filename: '
        f'{assets.get("map_yaml", "repo_map.yaml")}\n', encoding='utf-8')
    (tree / 'Master/ROS/nav2/nav2_params_20261120.yaml').write_text(
        'filter_mask_server:\n  ros__parameters:\n    yaml_filename: '
        f'{assets.get("keepout_yaml", "repo_keepout.yaml")}\n'
        'bt_navigator:\n  ros__parameters:\n'
        '    default_nav_to_pose_bt_xml: '
        f'{assets.get("bt_to_pose_xml", "repo_pose.xml")}\n'
        '    default_nav_through_poses_bt_xml: '
        f'{assets.get("bt_through_poses_xml", "repo_through.xml")}\n',
        encoding='utf-8')
    (root / 'current').symlink_to(Path('releases') / version)
    return tree


def test_host_updater_freezes_site_nav_assets_before_switching(tmp_path):
    """A site's absolute nav paths survive the switch and the next upgrade.
    站点自有的绝对导航路径必须在切换后仍可用，并在下一次升级中继续沿用。

    第 4 级（previous 发布树）只能撑过一次升级：v1.2.0 的站点路径在 v1.3.0 升级后
    还留在 previous 里，但 v1.4.0 升级时 previous 已换成只有相对路径的 v1.3.0，
    因此必须在切换前固化。
    站点自有的绝对导航路径必须在切换后仍可用，并在后续升级中一直沿用。
    """
    root = tmp_path / 'iir'
    assets = _site_assets(tmp_path)
    _seed_site_release(root, assets)
    record = root / 'site-nav-assets.json'
    stock_b = _params_bundle(tmp_path, 'host-b.tar.gz')
    stock_c = _params_bundle(tmp_path, 'host-c.tar.gz')
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)

    assert updater.apply(stock_b, version='1.3.0')['success']
    assert record.is_file(), '升级到只有相对路径的新树前没有固化站点资产'
    assert json.loads(record.read_text(encoding='utf-8')) == assets

    assert updater.apply(stock_c, version='1.4.0')['success']
    assert json.loads(record.read_text(encoding='utf-8')) == assets, \
        '第二次升级（previous 只剩相对路径）把固化的站点资产弄丢了'


def test_host_updater_keeps_a_stock_install_free_of_site_assets(tmp_path):
    """A stock release tree records no absolute paths and writes no record.
    出厂发布树不含绝对路径，因此不写站点资产记录。
    """
    root = tmp_path / 'iir'
    _seed_site_release(root, version='1.1.0')
    bundle = _params_bundle(tmp_path, 'host.tar.gz')
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)
    assert updater.apply(bundle, version='1.2.0')['success']
    assert not (root / 'site-nav-assets.json').exists()


def test_host_updater_restores_the_site_record_on_rollback(tmp_path):
    """A failed upgrade restores the pre-upgrade record before restarting.
    升级失败自动回滚时，必须先把 site-nav-assets.json 恢复到升级前状态再重启。

    否则重启后的旧服务会解析到失败版本的禁行掩膜。
    """
    root = tmp_path / 'iir'
    old = _site_assets(tmp_path)
    _seed_site_release(root, old, version='1.2.0')
    (root / 'current').unlink()
    _seed_site_release(root, version='1.3.0')
    (root / 'previous').symlink_to(Path('releases') / '1.2.0')
    record = root / 'site-nav-assets.json'
    # 刻意用与写入格式不同的排版，验证逐字节恢复。
    original = json.dumps(old, indent=4) + '\n'
    record.write_text(original, encoding='utf-8')

    fresh = tmp_path / 'site-v2'
    fresh.mkdir()
    updated = {name: str(fresh / Path(value).name) for name, value in old.items()}
    bundle = _params_bundle(tmp_path, 'host-v2.tar.gz', site_assets=updated)

    observed = []

    def restart():
        observed.append(record.read_text(encoding='utf-8') if record.is_file() else None)
        return True

    verdicts = iter([False, True])
    updater = HostUpdater(root, restart=restart, health_check=lambda: next(verdicts, True))

    result = updater.apply(bundle, version='1.4.0')

    assert result['success'] is False
    assert result['rolled_back'] is True
    assert (root / 'current').resolve() == (root / 'releases' / '1.3.0').resolve()
    assert record.read_text(encoding='utf-8') == original, '回滚没有恢复升级前的记录'
    assert observed[-1] == original, 'restart() 被调用时记录还没恢复'
    assert observed[0] != original, '升级期间记录应已是新版本掩膜'
    assert _resolve(root, 'keepout_yaml') == old['keepout_yaml'], \
        '回滚后导航解析到了失败版本的禁行掩膜'


def test_host_updater_drops_the_record_its_failed_upgrade_created(tmp_path):
    """A first upgrade that fails leaves no record behind at all.
    升级前没有记录时，失败回滚必须删掉本次新建的记录。

    否则下一次升级会沿用失败版本的禁行掩膜。
    """
    root = tmp_path / 'iir'
    old = _site_assets(tmp_path)
    _seed_site_release(root, old, version='1.2.0')
    record = root / 'site-nav-assets.json'
    assert not record.exists()

    fresh = tmp_path / 'site-v2'
    fresh.mkdir()
    updated = {name: str(fresh / Path(value).name) for name, value in old.items()}
    bundle = _params_bundle(tmp_path, 'host-v2.tar.gz', site_assets=updated)

    observed = []

    def restart():
        observed.append(record.read_text(encoding='utf-8') if record.is_file() else None)
        return True

    verdicts = iter([False, True])
    updater = HostUpdater(root, restart=restart, health_check=lambda: next(verdicts, True))

    result = updater.apply(bundle, version='1.4.0')

    assert result['success'] is False
    assert result['rolled_back'] is True
    assert (root / 'current').resolve() == (root / 'releases' / '1.2.0').resolve()
    assert not record.exists(), '回滚后仍留着失败升级写入的 site-nav-assets.json'
    assert observed[-1] is None, 'restart() 被调用时记录还没被删除'
    assert _resolve(root, 'keepout_yaml') == old['keepout_yaml']


def test_host_updater_removes_the_record_when_a_first_install_fails(tmp_path):
    """A failed first install removes current and the record it wrote.
    首次安装失败时同时删掉 current 与本次写入的记录。
    """
    root = tmp_path / 'iir'
    assets = _site_assets(tmp_path)
    bundle = _params_bundle(tmp_path, 'host.tar.gz', site_assets=assets)
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: False)

    result = updater.apply(bundle, version='1.0.0')

    assert result['success'] is False
    assert result['rolled_back'] is False
    assert not (root / 'current').exists()
    assert not (root / 'site-nav-assets.json').exists(), '失败的首装留下了记录'


def test_host_updater_refuses_a_site_with_a_missing_nav_asset(tmp_path):
    """A broken site deployment must fail before current is switched.
    站点部署损坏（掩膜丢失）时必须在切换 current 之前失败。
    """
    root = tmp_path / 'iir'
    assets = _site_assets(tmp_path)
    _seed_site_release(root, assets)
    before = (root / 'current').resolve()
    bundle = _params_bundle(tmp_path, 'host.tar.gz')
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)

    Path(assets['keepout_yaml']).unlink()
    with pytest.raises(ValueError, match='site nav assets missing'):
        updater.apply(bundle, version='1.3.0')

    assert (root / 'current').resolve() == before, '站点资产缺失时仍然切换了 current'
    assert not (root / 'releases' / '1.3.0').exists(), \
        '拒绝升级后仍留下了新发布树'
    assert not (root / 'site-nav-assets.json').exists()


def test_host_updater_refuses_a_site_whose_nav_assets_all_vanished(tmp_path):
    """A site whose assets all disappeared is broken, not a stock board.
    现场资产全部丢失说明部署已损坏，不能当成出厂机器放行。

    回退默认掩膜会让机器人静默失去禁行区，因此全部缺失同样必须拒绝升级。
    """
    root = tmp_path / 'iir'
    assets = _site_assets(tmp_path)
    _seed_site_release(root, assets)
    for value in assets.values():
        Path(value).unlink()
    before = (root / 'current').resolve()
    bundle = _params_bundle(tmp_path, 'host.tar.gz')
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)

    with pytest.raises(ValueError, match='site nav assets missing'):
        updater.apply(bundle, version='1.3.0')

    assert (root / 'current').resolve() == before, '现场资产全缺失时仍然切换了 current'
    assert not (root / 'releases' / '1.3.0').exists(), \
        '拒绝升级后仍留下了新发布树'
    assert not (root / 'site-nav-assets.json').exists()


def test_host_updater_migrates_site_assets_left_in_the_previous_tree(tmp_path):
    """The old agent wrote no record, so the next upgrade migrates from previous.
    旧代理第一次升级不写记录，新代理必须从 previous 迁移现场资产。

    v1（旧代理）从 1.2.0 直接切到 1.3.0：current -> 1.3.0、previous -> 1.2.0，
    没有 site-nav-assets.json。新代理升级到 1.4.0 时切换会覆盖 previous，因此
    必须在覆盖前把 v1 树里的现场绝对路径固化下来。
    """
    root = tmp_path / 'iir'
    assets = _site_assets(tmp_path)
    _seed_site_release(root, assets, version='1.2.0')
    (root / 'current').unlink()
    _seed_site_release(root, version='1.3.0')
    (root / 'previous').symlink_to(Path('releases') / '1.2.0')
    assert not (root / 'site-nav-assets.json').exists()

    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)
    assert updater.apply(_params_bundle(tmp_path, 'host-v3.tar.gz'),
                         version='1.4.0')['success']

    record = root / 'site-nav-assets.json'
    assert record.is_file(), '第二次升级没有从 previous 迁移现场资产'
    assert json.loads(record.read_text(encoding='utf-8')) == assets
    assert (root / 'current').resolve() == (root / 'releases' / '1.4.0').resolve()
    assert (root / 'previous').resolve() == (root / 'releases' / '1.3.0').resolve()

    # 第三次升级时 previous 已是只有相对路径的 1.3.0，固化记录仍必须保留。
    assert updater.apply(_params_bundle(tmp_path, 'host-v4.tar.gz'),
                         version='1.5.0')['success']
    assert json.loads(record.read_text(encoding='utf-8')) == assets, \
        '第三次升级把固化的现场资产弄丢了'

    # 升级后导航仍必须解析到现场掩膜，而不是发布树默认的全可通行掩膜。
    resolved = subprocess.run(
        [sys.executable, str(ASSET_CLI), '--name', 'keepout_yaml',
         '--params', str(root / 'current/Master/ROS/nav2/nav2_params_20261120.yaml'),
         '--base-dir', str(root)],
        capture_output=True, text=True)
    assert resolved.returncode == 0, resolved.stderr
    assert resolved.stdout.strip() == assets['keepout_yaml'], \
        '升级后导航没有沿用现场禁行掩膜'


def test_host_updater_lets_the_incoming_tree_override_the_stored_record(tmp_path):
    """A new release's site mask wins over the stored record, not the other way.
    新发布包带来的现场掩膜覆盖已有持久记录，不能被旧记录反盖。

    合并优先级固定为：current 随树绝对路径 > 已有 site-nav-assets.json >
    previous 随树绝对路径。
    """
    root = tmp_path / 'iir'
    old = _site_assets(tmp_path)
    _seed_site_release(root, old)
    record = root / 'site-nav-assets.json'
    record.write_text(json.dumps(old), encoding='utf-8')

    fresh = tmp_path / 'site-v2'
    fresh.mkdir()
    updated = {name: str(fresh / Path(value).name) for name, value in old.items()}
    bundle = _params_bundle(tmp_path, 'host-v2.tar.gz', site_assets=updated)
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)

    assert updater.apply(bundle, version='1.3.0')['success']

    saved = json.loads(record.read_text(encoding='utf-8'))
    assert saved == updated, '新树的现场掩膜没有覆盖旧持久记录'
    assert saved['keepout_yaml'] == updated['keepout_yaml']


def test_host_updater_refuses_a_stored_record_whose_assets_vanished(tmp_path):
    """A stored record is validated even when both trees carry only relative paths.
    current 与 previous 都是相对路径树时，已有持久记录仍必须逐项校验。

    记录里的掩膜在盘上缺失时必须拒绝切换 current，否则导航会静默落回默认
    全可通行掩膜。
    """
    root = tmp_path / 'iir'
    _seed_site_release(root)
    missing = tmp_path / 'stale' / 'gone_keepout.yaml'
    record = root / 'site-nav-assets.json'
    record.write_text(json.dumps({'keepout_yaml': str(missing)}), encoding='utf-8')
    before = (root / 'current').resolve()
    bundle = _params_bundle(tmp_path, 'host.tar.gz')
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)

    with pytest.raises(ValueError, match='site nav assets missing'):
        updater.apply(bundle, version='1.3.0')

    assert (root / 'current').resolve() == before, '记录中的掩膜缺失时仍然切换了 current'
    assert not (root / 'releases' / '1.3.0').exists(), '拒绝升级后仍留下了新发布树'


def test_host_updater_refuses_an_unreadable_site_record(tmp_path):
    """A corrupt record fails closed instead of being silently dropped.
    持久记录损坏时 fail-closed，绝不静默丢弃或继续升级。
    """
    root = tmp_path / 'iir'
    _seed_site_release(root)
    record = root / 'site-nav-assets.json'
    record.write_text('{not json', encoding='utf-8')
    before = (root / 'current').resolve()
    bundle = _params_bundle(tmp_path, 'host.tar.gz')
    updater = HostUpdater(root, restart=lambda: True, health_check=lambda: True)

    with pytest.raises(ValueError, match='record is unreadable'):
        updater.apply(bundle, version='1.3.0')

    assert (root / 'current').resolve() == before
    assert not (root / 'releases' / '1.3.0').exists()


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
