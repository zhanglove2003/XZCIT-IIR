"""Safe tar extraction for OTA uploads and installation artifacts.
OTA 上传包和安装产物的安全 tar 解包。

The extractor rejects tar slip, absolute paths, hard links and symlinks that
escape the destination root. Safe relative symlinks inside the root are
recreated after every regular file so a link can never redirect a later write.
解包器拒绝 Tar Slip、绝对路径、硬链接以及逃逸目标根目录的软链接。根目录内
安全的相对软链接会在所有普通文件写入完成后重建，链接无法把后续写入重定向到根外。
"""
from __future__ import annotations

import os
import re
import shutil
import tarfile
from pathlib import Path, PurePosixPath


class ArchiveError(ValueError):
    """Raised when an archive member is unsafe or unsupported.
    归档成员不安全或不受支持时抛出。
    """


_DRIVE_PREFIX = re.compile(r'^[A-Za-z]:')


def _member_path(member: tarfile.TarInfo) -> PurePosixPath:
    name = member.name
    if not name or '\x00' in name:
        raise ArchiveError(f'invalid archive path: {name!r}')
    if name.startswith('/') or name.startswith('\\') or _DRIVE_PREFIX.match(name):
        raise ArchiveError(f'absolute archive path: {name!r}')
    path = PurePosixPath(name)
    if any(part == '..' for part in path.parts):
        raise ArchiveError(f'path traversal in archive: {name!r}')
    return path


def _link_target(member: tarfile.TarInfo) -> PurePosixPath:
    link = member.linkname or ''
    if not link or '\x00' in link:
        raise ArchiveError(f'invalid link target: {link!r}')
    if link.startswith('/') or link.startswith('\\') or _DRIVE_PREFIX.match(link):
        raise ArchiveError(f'absolute link target: {member.name!r} -> {link!r}')
    combined = PurePosixPath(member.name).parent.joinpath(link)
    depth = 0
    for part in combined.parts:
        if part in ('', '.'):
            continue
        if part == '..':
            depth -= 1
            if depth < 0:
                raise ArchiveError(
                    f'link target escapes package root: {member.name!r} -> {link!r}')
        else:
            depth += 1
    return PurePosixPath(link)


def safe_extract_tar(archive: Path, destination: Path, *, data_only: bool = False) -> Path:
    """Safely extract one .tar.gz into a new destination directory.

    Uploaded packages use data_only to reject all links and ignore file modes.
    将 .tar.gz 安全解包到新的目标目录。上传包用 data_only 拒绝所有链接并忽略权限位。
    """
    archive = Path(archive)
    destination = Path(destination)
    if not archive.is_file():
        raise ArchiveError(f'archive does not exist: {archive}')
    if destination.exists() or destination.is_symlink():
        raise ArchiveError(f'destination already exists: {destination}')
    destination.mkdir(parents=True, exist_ok=False)
    try:
        with tarfile.open(archive, mode='r:gz') as tar:
            links = []
            for member in tar:
                relative = _member_path(member)
                if data_only and (member.issym() or member.islnk()):
                    raise ArchiveError(f'links are not allowed in OTA packages: {member.name!r}')
                if member.issym():
                    _link_target(member)
                    links.append((member, relative))
                    continue
                if member.islnk():
                    raise ArchiveError(
                        f'hard links are not allowed in upgrade artifacts: {member.name!r}')
                if member.isdir():
                    destination.joinpath(*relative.parts).mkdir(
                        parents=True, exist_ok=True)
                    continue
                if not member.isfile():
                    raise ArchiveError(
                        f'unsupported tar member type: {member.name!r}')
                target = destination.joinpath(*relative.parts)
                target.parent.mkdir(parents=True, exist_ok=True)
                source = tar.extractfile(member)
                if source is None:
                    raise ArchiveError(f'cannot read tar member: {member.name!r}')
                with source, target.open('wb') as stream:
                    shutil.copyfileobj(source, stream)
                # Preserve safe execute/read bits while stripping SUID/SGID/sticky and group/world write.
                # 保留安全的执行与只读权限位，同时剥离 SUID/SGID/粘滞位及组/其他写权限。
                if not data_only:
                    os.chmod(target, (member.mode & 0o755) | 0o600)
            # Recreate symlinks only after regular files exist; never let a
            # link directory receive a later write. 仅在所有普通文件后重建
            # 软链接；绝不让链接目录接收后续写入。
            for member, relative in links:
                target = destination.joinpath(*relative.parts)
                if target.exists() or target.is_symlink():
                    raise ArchiveError(f'duplicate archive path: {member.name!r}')
                target.parent.mkdir(parents=True, exist_ok=True)
                os.symlink(member.linkname, target)
    except Exception:
        shutil.rmtree(destination, ignore_errors=True)
        raise
    return destination


def remove_path(path: Path) -> None:
    """Remove a staging file or directory without following symlinks.
    删除 staging 文件或目录，不跟随符号链接。
    """
    path = Path(path)
    if path.is_symlink() or path.is_file():
        path.unlink()
    elif path.is_dir():
        shutil.rmtree(path)


__all__ = ['ArchiveError', 'safe_extract_tar', 'remove_path']
