from pathlib import Path
import os
import runpy
import shutil
import subprocess
import sys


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


def test_encoding_gate_covers_current_first_party_source_and_configuration(tmp_path: Path) -> None:
    scripts = tmp_path / 'scripts'
    scripts.mkdir()
    checker = scripts / 'check_encoding.py'
    shutil.copyfile(Path(__file__).resolve().parents[1] / 'scripts' / checker.name, checker)
    files = {
        'Master/Android/app/MainActivity.kt': b'\xef\xbb\xbf// BOM\n',
        'Master/Android/app/build.gradle.kts': b'// CRLF\r\n',
        'Master/ROS/ws/msg/Status.msg': b'string mode\r\n',
        'Master/ROS/ws/srv/Capture.srv': b'---\r\n',
        'Master/Web-Next/web/test/test.cjs': b'\xff\n',
        'deploy/systemd/iir.target': b'[Unit]\r\n',
        'deploy/Caddyfile': b'# CRLF\r\n',
        'deploy/wp5.env.example': b'IIR_NAME=value\r\n',
        'startup.s': b'.syntax unified\r\n',
    }
    for filename, contents in files.items():
        path = tmp_path / filename
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(contents)

    for filename in ('Drivers/CMSIS/vendor.s', 'target/generated.cjs', 'sample.png'):
        path = tmp_path / filename
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b'\x00\xff\r\n')

    result = subprocess.run([sys.executable, '-B', str(checker)], cwd=tmp_path, capture_output=True, text=True)
    assert result.returncode == 1, result.stdout + result.stderr
    violations = [line.strip()[2:].partition(': ')[0] for line in result.stdout.splitlines()
                  if line.strip().startswith('- ')]
    assert {Path(filename).as_posix() for filename in violations} == set(files)


def test_encoding_gate_checks_repositories_inside_a_build_directory(tmp_path: Path) -> None:
    repo = tmp_path / 'build' / 'project'
    scripts = repo / 'scripts'
    scripts.mkdir(parents=True)
    checker = scripts / 'check_encoding.py'
    shutil.copyfile(Path(__file__).resolve().parents[1] / 'scripts' / checker.name, checker)
    (repo / 'invalid.py').write_bytes(b'# CRLF\r\n')

    for paths in ([], ['invalid.py']):
        result = subprocess.run([sys.executable, '-B', str(checker), *paths], cwd=repo,
                                capture_output=True, text=True)
        assert result.returncode == 1, result.stdout + result.stderr
        assert 'invalid.py: contains CR/CRLF line ending' in result.stdout


def test_encoding_scan_prunes_excluded_subtrees(tmp_path, monkeypatch):
    checker = Path(__file__).resolve().parents[1] / 'scripts' / 'check_encoding.py'
    collect_files = runpy.run_path(str(checker))['collect_files']
    repo = tmp_path / 'source'
    included = repo / 'Drivers' / 'first_party.c'
    included.parent.mkdir(parents=True)
    included.touch()
    excluded = [repo / 'Master' / 'Web-Next' / 'target', repo / 'Drivers' / 'CMSIS']
    for directory in excluded:
        directory.mkdir(parents=True)
        (directory / 'ignored.py').touch()

    scandir = os.scandir

    def reject_excluded_scan(path):
        assert Path(path) not in excluded, f'walk entered excluded directory {path}'
        return scandir(path)

    monkeypatch.setattr(os, 'scandir', reject_excluded_scan)
    assert collect_files(repo, [], False) == [included]
    assert collect_files(repo, ['Drivers', str(excluded[0])], False) == [included]
