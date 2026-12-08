#!/usr/bin/env python3
"""Package the local fleet asset store into the assets-v1 release archive.
将本地车队资产仓打包为 assets-v1 发布归档。

The archive follows contract C-ASSETS@1: a deterministic tar.gz whose root
holds the MediaMTX and Caddy ARM64 executables plus the full voice model set
(excluding models/downloads). A sha256sum-compatible sidecar file is emitted
next to it so the operator can `gh release create assets-v1 ...`.
归档遵循 C-ASSETS@1 契约：确定性的 tar.gz，根目录包含 MediaMTX/Caddy ARM64 可执行文件
与完整语音模型集（排除 models/downloads）；同时在旁边生成 sha256sum 兼容的校验文件，
便于 operator 用 `gh release create assets-v1 ...` 上传。
"""

from __future__ import annotations

import argparse
import gzip
import hashlib
import os
import sys
import tarfile
import tempfile
from pathlib import Path
from typing import Iterable

ASSET_NAME = 'xzcit-iir-assets-v1.tar.gz'
SHA_NAME = ASSET_NAME + '.sha256'
DEFAULT_SOURCE_ROOT = Path('/mnt/data/xzcit-iir-fleet-assets')

# Files/dirs excluded from the models tree (download caches, not part of the product).
# 从 models 目录树中排除的文件/目录（下载缓存，不属于产品内容）。
MODELS_EXCLUDE_DIRS = {'downloads'}


class AssetError(RuntimeError):
    """Raised when the source store is incomplete or fails integrity checks.
    源资产仓不完整或完整性校验失败时抛出。
    """


def sha256_file(path: Path) -> str:
    """Return the lowercase hex SHA-256 digest of a file.
    返回文件的十六进制 SHA-256 摘要。
    """
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def resolve_caddy(store: Path) -> Path:
    """Resolve the Caddy executable regardless of store layout.
    兼容两种资产仓布局解析 Caddy 可执行文件。

    The contract places it at third_party/caddy/caddy in the archive, but the
    source store keeps either a third_party/caddy file or a third_party/caddy/
    directory. Both are accepted here.
    契约要求归档内为 third_party/caddy/caddy，但源仓可能是 third_party/caddy 文件或
    third_party/caddy/ 目录，此处两种都接受。
    """
    candidate = store / 'third_party' / 'caddy'
    if candidate.is_dir():
        return candidate / 'caddy'
    return candidate


def resolve_mediamtx(store: Path) -> Path:
    """Resolve the MediaMTX executable path inside the store.
    解析资产仓内 MediaMTX 可执行文件路径。
    """
    return store / 'third_party' / 'mediamtx' / 'mediamtx'


def require_file(path: Path, label: str) -> Path:
    """Ensure a required source file exists and is a regular file.
    确保必需的源文件存在且为普通文件。
    """
    if not path.is_file():
        raise AssetError(f'missing required asset ({label}): {path}')
    return path


def verify_sha256sums(directory: Path, base: Path | None = None) -> int:
    """Verify a SHA256SUMS manifest in directory against files under base.
    校验目录中的 SHA256SUMS 清单与 base 下文件是否一致。

    Returns the number of entries verified (0 when no manifest is present).
    返回已校验条目数（无清单时为 0）。
    """
    manifest = directory / 'SHA256SUMS'
    if not manifest.is_file():
        return 0
    root = base if base is not None else directory
    checked = 0
    for raw_line in manifest.read_text(encoding='utf-8').splitlines():
        line = raw_line.strip()
        if not line:
            continue
        parts = line.split(None, 1)
        if len(parts) != 2:
            raise AssetError(f'malformed SHA256SUMS entry: {raw_line!r}')
        expected, rel = parts[0], parts[1].lstrip('*')
        target = root / rel
        if not target.is_file():
            raise AssetError(f'SHA256SUMS references missing file: {target}')
        actual = sha256_file(target)
        if actual != expected.lower():
            raise AssetError(f'checksum mismatch for {target}: {actual} != {expected}')
        checked += 1
    return checked


def collect_models_entries(models_dir: Path) -> list[tuple[str, str, Path, int]]:
    """Collect deterministic archive entries for the models tree.
    为 models 目录树收集确定性的归档条目。

    Returns (arcname, kind, source, mode) tuples sorted by arcname; kind is
    'dir' or 'file'. The downloads/ subtree is skipped entirely.
    返回按 arcname 排序的 (arcname, kind, source, mode) 元组；kind 为 dir 或 file，
    downloads/ 子树被整体跳过。
    """
    entries: list[tuple[str, str, Path, int]] = []
    for current, dirnames, filenames in os.walk(models_dir, followlinks=False):
        current_path = Path(current)
        rel_dir = current_path.relative_to(models_dir)
        dirnames[:] = sorted(d for d in dirnames if d not in MODELS_EXCLUDE_DIRS)
        for name in dirnames:
            rel = rel_dir / name
            entries.append(('models/' + rel.as_posix(), 'dir', current_path / name, 0o755))
        for name in sorted(filenames):
            if name in MODELS_EXCLUDE_DIRS:
                continue
            rel = rel_dir / name
            entries.append(('models/' + rel.as_posix(), 'file', current_path / name, 0o644))
    return entries


def build_entry_list(store: Path) -> list[tuple[str, str, Path, int]]:
    """Assemble the full, sorted archive entry list for C-ASSETS@1.
    组装 C-ASSETS@1 的完整且已排序归档条目列表。
    """
    caddy = resolve_caddy(store)
    mediamtx = resolve_mediamtx(store)
    models_dir = store / 'models'
    require_file(caddy, 'third_party/caddy/caddy')
    require_file(mediamtx, 'third_party/mediamtx/mediamtx')
    if not models_dir.is_dir():
        raise AssetError(f'missing required asset (models/): {models_dir}')

    entries: list[tuple[str, str, Path, int]] = [
        ('third_party', 'dir', store / 'third_party', 0o755),
        ('third_party/caddy', 'dir', store / 'third_party' / 'caddy', 0o755),
        ('third_party/caddy/caddy', 'file', caddy, 0o755),
        ('third_party/mediamtx', 'dir', store / 'third_party' / 'mediamtx', 0o755),
        ('third_party/mediamtx/mediamtx', 'file', mediamtx, 0o755),
        ('models', 'dir', models_dir, 0o755),
    ]
    entries.extend(collect_models_entries(models_dir))
    entries.sort(key=lambda item: item[0])
    return entries


def _tarinfo(name: str, size: int, mode: int, type_flag: bytes) -> tarfile.TarInfo:
    """Build a normalized TarInfo for reproducible bytes.
    构造用于可复现字节流的规范化 TarInfo（归零 mtime/uid/gid 与用户名）。
    """
    info = tarfile.TarInfo(name)
    info.size = size
    info.mode = mode
    info.uid = 0
    info.gid = 0
    info.uname = ''
    info.gname = ''
    info.mtime = 0
    info.type = type_flag
    return info


def write_archive(entries: Iterable[tuple[str, str, Path, int]], destination: Path) -> None:
    """Write a deterministic gzip tar archive from the entry list.
    根据条目列表写出确定性的 gzip tar 归档。

    Gzip header mtime and filename are cleared so re-running yields identical
    bytes for an unchanged store.
    gzip 头部 mtime 与文件名被清空，保证资产仓不变时重复运行得到一致字节。
    """
    with destination.open('wb') as raw:
        with gzip.GzipFile(filename='', mode='wb', compresslevel=9, mtime=0, fileobj=raw) as gz:
            with tarfile.open(fileobj=gz, mode='w', format=tarfile.PAX_FORMAT) as tar:
                for arcname, kind, source, mode in entries:
                    if kind == 'dir':
                        tar.addfile(_tarinfo(arcname, 0, mode, tarfile.DIRTYPE))
                    else:
                        stat = source.stat()
                        info = _tarinfo(arcname, stat.st_size, mode, tarfile.REGTYPE)
                        with source.open('rb') as stream:
                            tar.addfile(info, stream)


def verify_archive(archive: Path) -> list[str]:
    """Return archive member names, asserting required entries are present.
    返回归档成员名，并断言必需条目齐备。
    """
    required = {
        'third_party/mediamtx/mediamtx',
        'third_party/caddy/caddy',
        'models/silero_vad.onnx',
    }
    with tarfile.open(archive, 'r:gz') as tar:
        names = tar.getnames()
    missing = sorted(required - set(names))
    if missing:
        raise AssetError(f'archive missing required entries: {missing}')
    if any(name.startswith('models/downloads') for name in names):
        raise AssetError('archive must not contain models/downloads')
    return names


def package_assets(source_root: Path, output_dir: Path) -> tuple[Path, Path, str, int]:
    """Build the assets tarball and sidecar, returning paths, digest and size.
    构建资产 tar 包与校验文件，返回路径、摘要与大小。
    """
    store = source_root.expanduser()
    if not store.is_dir():
        raise AssetError(f'source root is not a directory: {store}')

    # Verify integrity manifests before packaging (models and third_party).
    # 打包前校验完整性清单（models 与 third_party）。
    verify_sha256sums(store / 'models')
    verify_sha256sums(store / 'third_party')

    entries = build_entry_list(store)

    output_dir = output_dir.expanduser()
    output_dir.mkdir(parents=True, exist_ok=True)
    archive = output_dir / ASSET_NAME
    sidecar = output_dir / SHA_NAME

    fd, temp_name = tempfile.mkstemp(prefix=ASSET_NAME + '.', dir=output_dir)
    os.close(fd)
    temp_path = Path(temp_name)
    try:
        write_archive(entries, temp_path)
        verify_archive(temp_path)
        digest = sha256_file(temp_path)
        os.replace(temp_path, archive)
    finally:
        if temp_path.exists():
            temp_path.unlink()

    size = archive.stat().st_size
    sidecar.write_text(f'{digest}  {ASSET_NAME}\n', encoding='utf-8', newline='\n')
    return archive, sidecar, digest, size


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse CLI arguments.
    解析命令行参数。
    """
    parser = argparse.ArgumentParser(
        description='Package the fleet asset store into xzcit-iir-assets-v1.tar.gz + .sha256.')
    parser.add_argument(
        '--source-root',
        default=str(DEFAULT_SOURCE_ROOT),
        help=f'local asset store path (default: {DEFAULT_SOURCE_ROOT})',
    )
    parser.add_argument(
        '--output-dir',
        default='.',
        help='directory to write the tarball and .sha256 sidecar (default: current dir)',
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Entry point.
    命令行入口。
    """
    args = parse_args(argv)
    try:
        archive, sidecar, digest, size = package_assets(
            Path(args.source_root), Path(args.output_dir))
    except AssetError as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 1

    mib = size / (1024 * 1024)
    print(f'assets tarball: {archive}')
    print(f'sha256 file:   {sidecar}')
    print(f'size:          {size} bytes ({mib:.1f} MiB)')
    print(f'sha256:        {digest}')
    return 0


if __name__ == '__main__':
    sys.exit(main())