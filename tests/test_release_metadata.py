"""Check the digests consumed by the phone, OTA and GitHub bootstrap.
验证手机端、OTA 与 GitHub 装机入口消费的发布摘要。
"""

import hashlib
import json
import subprocess
import sys
import tarfile
from datetime import datetime, timezone
from pathlib import Path


SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
PACKAGE = 'xzcit-iir-ota-1.2.3.tar.gz'
FIRMWARE = 'xzcit_iir_diff.bin'


def run_writer(directory):
    return subprocess.run(
        [sys.executable, str(SCRIPTS / 'write_release_metadata.py'), '--version', '1.2.3', '--tag', 'v1.2.3',
         '--repository', 'owner/repo', '--package', PACKAGE, '--firmware', FIRMWARE],
        cwd=directory, capture_output=True, text=True,
    )


def test_release_metadata_preserves_flat_android_fields_and_bootstrap_checksums(tmp_path):
    package = b'example OTA package' * 65536
    firmware = b''
    (tmp_path / PACKAGE).write_bytes(package)
    (tmp_path / FIRMWARE).write_bytes(firmware)
    run_writer(tmp_path).check_returncode()

    latest = (tmp_path / 'latest.json').read_bytes()
    manifest = json.loads(latest)
    published = datetime.strptime(manifest.pop('published_at'), '%Y-%m-%dT%H:%M:%SZ')
    assert published.replace(tzinfo=timezone.utc) <= datetime.now(timezone.utc)
    assert manifest == {
        'schema_version': 1,
        'version': '1.2.3',
        'tag': 'v1.2.3',
        'package': PACKAGE,
        'package_sha256': hashlib.sha256(package).hexdigest(),
        'package_size': len(package),
        'firmware': FIRMWARE,
        'firmware_sha256': hashlib.sha256(firmware).hexdigest(),
        'download': {'package': f'https://github.com/owner/repo/releases/download/v1.2.3/{PACKAGE}'},
    }
    assert latest.endswith(b'\n') and b'\r' not in latest
    assert (tmp_path / 'SHA256SUMS').read_bytes() == ''.join(
        f'{hashlib.sha256((tmp_path / name).read_bytes()).hexdigest()}  {name}\n'
        for name in sorted(['latest.json', PACKAGE, FIRMWARE])
    ).encode('utf-8')


def test_missing_artifact_fails_before_creating_metadata(tmp_path):
    (tmp_path / PACKAGE).write_bytes(b'example OTA package')
    result = run_writer(tmp_path)
    assert result.returncode != 0
    assert FIRMWARE in result.stderr
    assert not (tmp_path / 'latest.json').exists()
    assert not (tmp_path / 'SHA256SUMS').exists()


def test_ota_builder_cli_hashes_the_staged_firmware(tmp_path):
    firmware = bytes(range(256)) * 8192
    (tmp_path / FIRMWARE).write_bytes(firmware)
    subprocess.run(
        [sys.executable, str(SCRIPTS / 'build_ota_package.py'), '--version', '1.2.3',
         '--firmware', FIRMWARE, '--output', PACKAGE], cwd=tmp_path, check=True,
    )
    with tarfile.open(tmp_path / PACKAGE) as archive:
        manifest = json.load(archive.extractfile('manifest.json'))
        entry = manifest['artifacts']['firmware']
        assert archive.extractfile(entry['path']).read() == firmware
    assert entry['sha256'] == hashlib.sha256(firmware).hexdigest()
    assert entry['size_bytes'] == len(firmware)


def test_fleet_asset_cli_verifies_input_and_writes_archive_sidecar(tmp_path):
    source = tmp_path / 'source'
    (source / 'models').mkdir(parents=True)
    (source / 'third_party/mediamtx').mkdir(parents=True)
    (source / 'third_party/caddy').write_bytes(b'caddy')
    (source / 'third_party/mediamtx/mediamtx').write_bytes(b'mediamtx')
    model = source / 'models/silero_vad.onnx'
    model.write_bytes(b'voice model')
    checksum = hashlib.sha256(model.read_bytes()).hexdigest()
    (model.parent / 'SHA256SUMS').write_text(f'{checksum}  {model.name}\n', encoding='utf-8')
    command = [sys.executable, str(SCRIPTS / 'package_fleet_assets.py'), '--source-root', 'source']
    subprocess.run(command, cwd=tmp_path, check=True)
    archive = tmp_path / 'xzcit-iir-assets-v1.tar.gz'
    sidecar = archive.with_suffix('.gz.sha256')
    digest = hashlib.sha256(archive.read_bytes()).hexdigest()
    assert sidecar.read_bytes() == f'{digest}  {archive.name}\n'.encode('utf-8')

    model.write_bytes(b'changed model')
    result = subprocess.run(command, cwd=tmp_path, capture_output=True, text=True)
    assert result.returncode != 0
    assert 'checksum mismatch' in result.stderr
    assert hashlib.sha256(archive.read_bytes()).hexdigest() == digest
