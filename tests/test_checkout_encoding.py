from pathlib import Path
import shutil
import subprocess


def test_git_checkout_preserves_lf_and_binary_bytes(tmp_path: Path) -> None:
    subprocess.run(['git', 'init', '--quiet', str(tmp_path)], check=True)
    subprocess.run(['git', 'config', 'core.autocrlf', 'true'], cwd=tmp_path, check=True)

    attributes = Path(__file__).resolve().parents[1] / '.gitattributes'
    shutil.copyfile(attributes, tmp_path / attributes.name)

    files = {
        'launcher.sh': b'#!/usr/bin/env bash\nexit 0\n',
        'notes.md': b'# Notes\n\nBody\n',
        'sample.bin': b'\x00\xff\r\n\x00\n',
        'Drivers/CMSIS/Include/vendor.h': b'#pragma once\r\n',
        'Drivers/STM32F4xx_HAL_Driver/Inc/vendor.h': b'#pragma once\r\n',
        'Middlewares/Third_Party/FreeRTOS/vendor.h': b'#pragma once\r\n',
    }
    for filename, contents in files.items():
        path = tmp_path / filename
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(contents)
    subprocess.run(['git', 'add', '.'], cwd=tmp_path, check=True)

    for filename in files:
        (tmp_path / filename).unlink()
    subprocess.run(['git', 'checkout-index', '--all'], cwd=tmp_path, check=True)

    for filename, contents in files.items():
        assert (tmp_path / filename).read_bytes() == contents, filename
