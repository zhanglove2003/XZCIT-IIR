"""Flash, host and model backends.
刷写、主机与模型后端。

Host and model installation follow one strict file-to-directory contract:
the API receives a file artifact, verifies its SHA256, safely extracts or
copies it into ``.staging-<version>``, validates required entries, atomically
renames the staging directory to ``<version>`` and only then switches the
``current`` symlink. A failed restart or health check rolls the symlink back.
主机与模型安装遵循严格的“文件 -> 目录”契约：API 接收文件产物，校验 SHA256，
安全解包或复制到 ``.staging-<version>``，校验必需入口后原子重命名为
``<version>``，最后才切换 ``current`` 软链接；重启或健康检查失败时自动回滚。
"""
from __future__ import annotations

import json
import os
import re
import shutil
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Protocol

from .archive import remove_path, safe_extract_tar
from .manifest import verify_sha256


class FlashError(RuntimeError):
    """Raised when STM32 flashing or verification fails.
    STM32 刷写或校验失败时抛出。
    """


@dataclass


class FlashResult:
    """Result of one mocked/real flashing operation.
    一次模拟/真实刷写操作的结果。
    """

    success: bool
    version: str = ''
    message: str = ''
    rolled_back: bool = False


class FlasherBackend(Protocol):
    """Protocol for the STM32 flasher backend.
    STM32 刷写后端的协议。
    """

    def flash(self, firmware: Path, *, version: str, progress: Callable[[int, str], None]) -> FlashResult:
        """Flash one firmware image and return the result.
        刷写一份固件镜像并返回结果。
        """


_VERSION_RE = re.compile(r'^[0-9A-Za-z](?:[0-9A-Za-z._-]{0,63})$')
_HOST_ENTRY = ('deploy', 'health.sh')
_MODEL_FILE = 'defect.rknn'
_LABELS_FILE = 'labels.txt'
_SITE_RECORD_NAME = 'site-nav-assets.json'
_SITE_ASSETS = (
    ('map_yaml', ('Master', 'ROS', 'config', 'localization_params.yaml'),
     'map_server.ros__parameters.yaml_filename'),
    ('keepout_yaml', ('Master', 'ROS', 'nav2', 'nav2_params_20261120.yaml'),
     'filter_mask_server.ros__parameters.yaml_filename'),
    ('bt_to_pose_xml', ('Master', 'ROS', 'nav2', 'nav2_params_20261120.yaml'),
     'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml'),
    ('bt_through_poses_xml', ('Master', 'ROS', 'nav2', 'nav2_params_20261120.yaml'),
     'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml'),
)


def _checked_version(version: str) -> str:
    """Validate a release/model version used as one path component.
    校验作为单个路径分量使用的发布/模型版本号。
    """
    text = str(version or '')
    if not _VERSION_RE.fullmatch(text):
        raise ValueError(f'invalid artifact version for installation: {version!r}')
    return text


def _verify_sha256(path: Path, expected_sha256: str | None) -> None:
    if expected_sha256 is not None and not verify_sha256(path, expected_sha256):
        raise ValueError(f'artifact sha256 mismatch: {path.name}')


def _atomic_link(link: Path, target: Path) -> None:
    """Atomically replace a symlink without deleting its target.
    原子替换符号链接，不删除目标目录。
    """
    temp = link.with_name(link.name + '.new')
    if temp.exists() or temp.is_symlink():
        temp.unlink()
    os.symlink(target, temp)
    os.replace(temp, link)


def _yaml_scalar(text: str) -> str:
    """Read one plain or quoted scalar out of a params YAML file.
    从 params YAML 文本中取一个普通或带引号的标量。

    ``HostUpdater`` must not add a YAML dependency to the OTA agent (an already
    installed board never re-runs the dependency installer), so the four site
    keys are read by walking indentation. The keys live in flat
    ``<node>:/ros__parameters:/<key>:`` maps, which this handles; anything it
    cannot read yields an empty string and is treated as unset.
    ``HostUpdater`` 不能给 OTA 代理新增 YAML 依赖（已安装的板子不会重跑依赖安装），
    所以四个站点键用缩进逐层匹配读取。这些键位于扁平的
    ``<node>:/ros__parameters:/<key>:`` 映射里；读不出的情况返回空串，按未配置处理。
    """
    value = text.strip()
    if value[:1] in ('"', "'"):
        quote = value[0]
        end = value.find(quote, 1)
        if end > 0:
            return value[1:end].strip()
        return ''
    return value.split(' #', 1)[0].strip()


def _read_params_scalar(params_file: Path, dotted_key: str) -> str:
    """Return the scalar at ``dotted_key`` in a params YAML file, '' if absent.

    Matches the dotted key against the block nesting the file already has, so a
    block that lacks the key cannot borrow the same key from a sibling block.
    按文件自身的块嵌套逐层匹配点号键；某个块里没有该键时不会误取相邻同名的键。
    """
    if not params_file.is_file():
        return ''
    parts = dotted_key.split('.')
    stack: list[tuple[int, str]] = []
    try:
        lines = params_file.read_text(encoding='utf-8').splitlines()
    except OSError:
        return ''
    for raw in lines:
        stripped = raw.strip()
        if not stripped or stripped.startswith('#'):
            continue
        indent = len(raw) - len(raw.lstrip(' '))
        while stack and stack[-1][0] >= indent:
            stack.pop()
        if stripped.startswith('- ') or ':' not in stripped:
            continue
        key, _, rest = stripped.partition(':')
        value = _yaml_scalar(rest)
        if [name for _, name in stack] + [key.strip()] == parts:
            return value
        if not value:
            stack.append((indent, key.strip()))
    return ''


def _read_site_assets(tree: Path) -> dict:
    """Collect the site's own absolute asset paths recorded in a release tree.
    读取一棵发布树 in-tree params 里记录的站点自有绝对路径。

    Only absolute values count: the repo-shipped relative paths mean "not
    configured". The four are read as a group so the caller can tell a real
    site deployment from a stock one.
    只有绝对路径才算站点配置，仓库内相对路径表示“未配置”。四个成组读取，便于
    调用方区分真正的站点部署与出厂默认。
    """
    recorded: dict[str, str] = {}
    for name, relative, dotted_key in _SITE_ASSETS:
        value = os.path.expanduser(
            os.path.expandvars(_read_params_scalar(tree.joinpath(*relative), dotted_key)))
        if value and os.path.isabs(value):
            recorded[name] = value
    return recorded


_SITE_SNAPSHOT_NAME = 'site-nav-assets.json.previous'


def _snapshot_site_assets(root: Path) -> None:
    """Snapshot ``site-nav-assets.json`` before an upgrade overwrites it.
    覆写 site-nav-assets.json 之前先对它的原状拍快照。

    The snapshot is written atomically next to the record and keeps the exact
    original text plus whether the record existed at all, so ``rollback`` can put
    the board back into the state it was running before the failed upgrade.
    快照原子落盘在记录旁边，保存原始文本，并记录升级前是否存在该文件，回滚因此
    能把板端恢复到失败升级之前的状态。
    """
    record_path = root / _SITE_RECORD_NAME
    snapshot = root / _SITE_SNAPSHOT_NAME
    if record_path.is_file():
        try:
            raw = record_path.read_text(encoding='utf-8')
        except OSError as exc:
            raise ValueError(f'site nav asset record is unreadable: {record_path} ({exc})')
        payload = {'present': True, 'raw': raw}
    else:
        payload = {'present': False}
    temp = snapshot.with_name(snapshot.name + '.new')
    temp.write_text(json.dumps(payload, ensure_ascii=False) + '\n', encoding='utf-8')
    os.replace(temp, snapshot)


def _restore_site_assets(root: Path) -> bool:
    """Restore ``site-nav-assets.json`` from the pre-upgrade snapshot.
    按升级前快照恢复 site-nav-assets.json。

    Returns True when a snapshot was found and applied. A snapshot that recorded
    no record removes the one this upgrade wrote; a snapshot holding the original
    text restores it byte for byte.
    找到并应用了快照时返回 True：快照记的是“升级前不存在”就删掉本次写入的记录，
    记的是原文就逐字节恢复。
    """
    snapshot = root / _SITE_SNAPSHOT_NAME
    if not snapshot.is_file():
        return False
    try:
        payload = json.loads(snapshot.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        # 回滚是恢复路径：快照坏了不能把回滚本身也弄崩，保持记录现状。
        return False
    if not isinstance(payload, dict) or 'present' not in payload:
        return False
    record_path = root / _SITE_RECORD_NAME
    if payload.get('present'):
        raw = payload.get('raw')
        if not isinstance(raw, str):
            return False
        temp = record_path.with_name(record_path.name + '.new')
        temp.write_text(raw, encoding='utf-8')
        os.replace(temp, record_path)
        return True
    record_path.unlink(missing_ok=True)
    return True


def _persist_site_assets(root: Path, incoming: Path,
                         outgoing: Path | None = None) -> None:
    """Freeze the site's nav assets into ``root`` before ``current`` is switched.
    在切换 ``current`` 前把站点导航资产固化到部署根。

    After the switch, ``current`` points at the new tree whose params hold
    repo-relative paths, so the site's absolute paths would become unreachable.
    Four sources are merged with a fixed priority -- the incoming release, the
    tree that is running now, the stored record, and the older ``previous``
    tree -- so a new site mask shipped by the release overrides a stale record,
    and the tree that is about to become ``previous`` is captured before the
    switch overwrites that link. Every effective entry is then validated: a
    missing file, an unreadable record or a malformed record refuses the upgrade
    before ``current`` is touched, so the board never silently falls back to the
    all-free default mask. Only a board with relative paths everywhere and no
    record passes through without writing one.
    切换后 ``current`` 指向 params 只有仓库内相对路径的新树，站点的绝对路径就读不
    到了。四个来源按固定优先级合并——即将上线的新树 > 正在运行的 current 树 >
    已有持久记录 > 更早的 previous 树——新发布包带来的现场掩膜因此覆盖过期记录，
    即将变成 previous 的现有树也在软链被改写前被捕获。合并后的每一项都要校验：
    文件缺失、记录不可读或记录格式损坏，都在改动 ``current`` 之前拒绝升级，绝不
    静默退回“全部通行”的默认掩膜。只有各处都是相对路径且没有记录的机器才直接
    放行、不写记录。
    """
    if not incoming.is_dir():
        return
    record_path = root / _SITE_RECORD_NAME
    merged: dict[str, str] = {}
    previous = root / 'previous'
    if previous.is_dir():
        merged.update(_read_site_assets(previous))
    if record_path.is_file():
        try:
            stored = json.loads(record_path.read_text(encoding='utf-8'))
        except (OSError, ValueError) as exc:
            raise ValueError(f'site nav asset record is unreadable: {record_path} ({exc})')
        if not isinstance(stored, dict):
            raise ValueError(f'site nav asset record is malformed: {record_path}')
        merged.update({str(key): str(value) for key, value in stored.items() if value})
    if outgoing is not None and Path(outgoing).is_dir():
        merged.update(_read_site_assets(Path(outgoing)))
    merged.update(_read_site_assets(incoming))
    if not merged:
        return
    missing = [name for name in sorted(merged) if not os.path.isfile(merged[name])]
    if missing:
        details = '、'.join(f'{name} = {merged[name]}' for name in missing)
        raise ValueError(
            f'site nav assets missing, refusing to switch current: {details}')
    # 覆写之前留快照：apply 内的自动回滚与之后的显式 rollback() 都靠它恢复。
    # Snapshot before overwriting so both the automatic and explicit rollback can
    # put the record back to the state the board was running.
    _snapshot_site_assets(root)
    temp = record_path.with_name(record_path.name + '.new')
    temp.write_text(json.dumps(merged, ensure_ascii=False, indent=2, sort_keys=True) + '\n',
                    encoding='utf-8')
    os.replace(temp, record_path)


def _prepare_staging(directory: Path) -> Path:
    if directory.exists() or directory.is_symlink():
        remove_path(directory)
    return directory


def _switch_current(link: Path, previous: Path, destination: Path) -> Path | None:
    """Atomically switch ``link`` and record its previous target.
    原子切换 ``link``，并记录其上一目标。

    Returns the previous target when ``link`` was already a symlink; returns
    ``None`` for a first install. A non-symlink ``current`` is rejected so a
    stray directory is never silently replaced.
    若 ``link`` 原本是软链接则返回上一目标；首次安装返回 ``None``。若
    ``current`` 不是软链接则拒绝，避免静默替换误放的目录。

    When there is no current link, any stale ``previous`` symlink is removed:
    a first install has nothing valid to roll back to.
    没有 current 链接时清除残留的 ``previous`` 软链接：首次安装没有可回滚
    的有效版本。
    """
    previous_target = None
    if link.is_symlink():
        previous_target = Path(os.readlink(link))
        _atomic_link(previous, previous_target)
    elif link.exists():
        raise ValueError(f'current release path must be a symlink: {link}')
    elif previous.is_symlink():
        previous.unlink()
    _atomic_link(link, destination)
    return previous_target


class HostUpdater:
    """Real host updater using atomic /opt/iir/current symlinks.
    使用 /opt/iir/current 原子软链接的真实主机更新器。
    """

    def __init__(self, root: Path, *, restart: Callable[[], bool],
                 health_check: Callable[[], bool]):
        self.root = Path(root)
        self.restart = restart
        self.health_check = health_check

    def apply(self, archive: Path, *, version: str,
              expected_sha256: str | None = None,
              restart: bool = True) -> dict:
        """Install a host .tar.gz release and atomically switch current.
        安装主机 .tar.gz 发布包并原子切换 current。

        A restart/health failure rolls the current symlink back to the previous
        release. On a first install there is no previous release, so the failed
        current symlink is removed: services must fail closed rather than keep
        running the failed release.
        重启或健康检查失败时将 current 软链接回滚到上一发布。首次安装没有上一
        发布，因此删除失败的 current 软链接：服务必须失败关闭，不能继续运行
        失败版本。
        """
        archive = Path(archive)
        if archive.is_dir():
            raise ValueError('host artifact must be a .tar.gz file, not a directory')
        if not archive.is_file():
            raise FileNotFoundError(archive)
        if not archive.name.endswith('.tar.gz'):
            raise ValueError('host artifact must be a .tar.gz file')
        _verify_sha256(archive, expected_sha256)
        version = _checked_version(version)
        releases = self.root / 'releases'
        releases.mkdir(parents=True, exist_ok=True)
        current = self.root / 'current'
        if current.exists() and not current.is_symlink():
            raise ValueError(f'current release path must be a symlink: {current}')
        staging = _prepare_staging(releases / f'.staging-{version}')
        try:
            safe_extract_tar(archive, staging)
            entry = staging.joinpath(*_HOST_ENTRY)
            if not entry.is_file():
                raise ValueError(
                    'host package missing required entry: deploy/health.sh')
            destination = releases / version
            if destination.exists() or destination.is_symlink():
                raise FileExistsError(f'release already exists: {destination}')
            os.rename(staging, destination)
        except Exception:
            remove_path(staging)
            raise

        current = self.root / 'current'
        try:
            # 新树已在 releases 里、尚未切换：此时才能读到它的 params，让新发布包
            # 带来的现场掩膜覆盖过期记录，也才能读到即将变成 previous 的现有树。
            # 校验失败时不切换：删掉刚放好的新树，板端继续运行原发布。
            _persist_site_assets(self.root, destination, current)
        except ValueError:
            remove_path(destination)
            raise
        previous = self.root / 'previous'
        previous_target = _switch_current(current, previous, destination)
        if (restart and not self.restart()) or not self.health_check():
            if previous_target is None:
                # First install: there is no previous release to restore.
                # Remove current so services fail closed instead of running the
                # failed release.
                # 首次安装没有可恢复的上一发布。删除 current，让服务失败关闭，
                # 而不是继续运行失败版本。
                current.unlink(missing_ok=True)
                # 首次安装失败：把本次新建的 site-nav-assets.json 一并撤销。
                _restore_site_assets(self.root)
                rollback = {'success': False,
                            'message': 'no previous release; current removed'}
            else:
                rollback = self.rollback()
            return {'success': False, 'rolled_back': rollback['success'] is True,
                    'message': 'host update failed', 'rollback': rollback}
        return {'success': True, 'version': destination.name}

    def rollback(self) -> dict:
        """Switch current back to previous and restart services.
        将 current 切回 previous 并重启服务。
        """
        current = self.root / 'current'
        previous = self.root / 'previous'
        if not previous.is_symlink():
            return {'success': False, 'message': 'no previous release'}
        target = Path(os.readlink(previous))
        _atomic_link(current, target)
        # 重启之前先恢复升级前的记录，避免旧服务解析到失败版本的禁行掩膜。
        _restore_site_assets(self.root)
        restarted = self.restart()
        return {'success': restarted and self.health_check(), 'version': target.name}


class ModelUpdater:
    """Real RKNN model hot updater with atomic current symlink.
    使用原子 current 软链接的真实 RKNN 模型热更新器。
    """

    def __init__(self, root: Path, *, restart: Callable[[], bool],
                 health_check: Callable[[], bool]):
        self.root = Path(root)
        self.restart = restart
        self.health_check = health_check

    def apply(self, artifact: Path, *, version: str,
              expected_sha256: str | None = None,
              labels_file: Path | None = None) -> dict:
        """Install one .rknn file or a .tar.gz model bundle.
        安装单个 .rknn 文件或 .tar.gz 模型包。

        The staging directory is validated before the atomic rename. A service
        restart/health failure rolls back ``models/current``; on a first install
        the failed current symlink is removed so the vision service fails closed.
        校验通过后才原子重命名 staging 目录。服务重启或健康检查失败时回滚
        ``models/current``；首次安装则删除失败的 current 软链接，让视觉服务
        失败关闭。
        """
        artifact = Path(artifact)
        if artifact.is_dir():
            raise ValueError(
                'model artifact must be a .rknn file or .tar.gz bundle, not a directory')
        if not artifact.is_file():
            raise FileNotFoundError(artifact)
        if not (artifact.name.endswith('.rknn') or artifact.name.endswith('.tar.gz')):
            raise ValueError('model artifact must be a .rknn file or .tar.gz bundle')
        _verify_sha256(artifact, expected_sha256)
        version = _checked_version(version)
        models = self.root / 'models'
        models.mkdir(parents=True, exist_ok=True)
        current = models / 'current'
        if current.exists() and not current.is_symlink():
            raise ValueError(f'current model path must be a symlink: {current}')
        staging = _prepare_staging(models / f'.staging-{version}')
        try:
            if artifact.name.endswith('.tar.gz'):
                safe_extract_tar(artifact, staging)
            else:
                staging.mkdir(parents=True, exist_ok=False)
                shutil.copyfile(artifact, staging / _MODEL_FILE)
                if labels_file is not None:
                    labels = Path(labels_file)
                    if not labels.is_file() or labels.stat().st_size == 0:
                        raise ValueError('labels file missing or empty')
                    shutil.copyfile(labels, staging / _LABELS_FILE)
                else:
                    inherited = models / 'current' / _LABELS_FILE
                    if not inherited.is_file() or inherited.stat().st_size == 0:
                        raise ValueError(
                            'model bundle must include labels.txt when no current labels exist')
                    shutil.copyfile(inherited, staging / _LABELS_FILE)
            for name in (_MODEL_FILE, _LABELS_FILE):
                candidate = staging / name
                if not candidate.is_file() or candidate.stat().st_size == 0:
                    raise ValueError(f'model bundle missing non-empty {name}')
            destination = models / version
            if destination.exists() or destination.is_symlink():
                raise FileExistsError(f'model release already exists: {destination}')
            os.rename(staging, destination)
        except Exception:
            remove_path(staging)
            raise

        current = models / 'current'
        previous = models / 'previous'
        previous_target = _switch_current(current, previous, destination)
        if not self.restart() or not self.health_check():
            if previous_target is None:
                # First install: fail closed with no current model.
                # 首次安装：没有 current 模型，保持失败关闭。
                current.unlink(missing_ok=True)
                rollback = {'success': False,
                            'message': 'no previous model; current removed'}
            else:
                rollback = self.rollback()
            return {'success': False, 'rolled_back': rollback['success'] is True,
                    'message': 'model update failed', 'rollback': rollback}
        return {'success': True, 'version': destination.name}

    def rollback(self) -> dict:
        """Switch model current back to previous.
        将模型 current 切回 previous。
        """
        current = self.root / 'models' / 'current'
        previous = self.root / 'models' / 'previous'
        if not previous.is_symlink():
            return {'success': False, 'message': 'no previous model'}
        target = Path(os.readlink(previous))
        _atomic_link(current, target)
        restarted = self.restart()
        return {'success': restarted and self.health_check(), 'version': target.name}


__all__ = [
    'FlashError', 'FlashResult', 'FlasherBackend', 'HostUpdater',
    'ModelUpdater',
]
