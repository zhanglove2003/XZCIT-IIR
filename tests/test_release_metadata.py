"""Check the release metadata consumed by the phone and GitHub bootstrap.
验证手机端和 GitHub 装机入口消费的发布元数据。
"""

import hashlib
import json
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/write_release_metadata.py'
PACKAGE = 'xzcit-iir-ota-1.2.3.tar.gz'
FIRMWARE = 'xzcit_iir_diff.bin'


def run_writer(directory):
    return subprocess.run(
        [sys.executable, str(SCRIPT), '--version', '1.2.3', '--tag', 'v1.2.3',
         '--repository', 'owner/repo', '--package', PACKAGE, '--firmware', FIRMWARE],
        cwd=directory, capture_output=True, text=True,
    )


def test_release_metadata_preserves_flat_android_fields_and_bootstrap_checksums(tmp_path):
    package = b'example OTA package'
    firmware = b'example firmware'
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
