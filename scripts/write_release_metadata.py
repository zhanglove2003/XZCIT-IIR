#!/usr/bin/env python3
"""Write the published latest.json and SHA256SUMS for an OTA release.
生成 OTA 发布所需的 latest.json 和 SHA256SUMS。
"""

import argparse
import hashlib
import json
from datetime import datetime, timezone
from pathlib import Path


def sha256_file(path: Path) -> str:
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--version', required=True)
    parser.add_argument('--tag', required=True)
    parser.add_argument('--repository', required=True)
    parser.add_argument('--package', required=True, type=Path)
    parser.add_argument('--firmware', required=True, type=Path)
    args = parser.parse_args()

    package = args.package.name
    firmware = args.firmware.name
    document = Path('latest.json')
    checksum_file = Path('SHA256SUMS')
    if len({package, firmware, document.name, checksum_file.name}) != 4:
        parser.error('package and firmware must have distinct release asset names')
    try:
        package_sha = sha256_file(args.package)
        firmware_sha = sha256_file(args.firmware)
        package_size = args.package.stat().st_size
    except OSError as exc:
        parser.exit(1, f'{exc}\n')

    latest = {
        'schema_version': 1,
        'version': args.version,
        'tag': args.tag,
        'package': package,
        'package_sha256': package_sha,
        'package_size': package_size,
        'firmware': firmware,
        'firmware_sha256': firmware_sha,
        'published_at': datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ'),
        'download': {
            'package': f'https://github.com/{args.repository}/releases/download/{args.tag}/{package}',
        },
    }
    document.write_text(json.dumps(latest, ensure_ascii=False, separators=(',', ':')) + '\n',
                        encoding='utf-8', newline='\n')

    checksums = {package: package_sha, firmware: firmware_sha, document.name: sha256_file(document)}
    checksum_file.write_text(
        ''.join(f'{checksums[name]}  {name}\n' for name in sorted(checksums)),
        encoding='utf-8', newline='\n',
    )
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
