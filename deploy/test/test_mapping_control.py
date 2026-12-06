"""Mapping control tests use fake systemd and ROS commands, never robot hardware."""

import os
from pathlib import Path
import subprocess

import pytest


CONTROL = Path(__file__).resolve().parents[1] / 'mapping-control.sh'


@pytest.fixture
def mapping_env(tmp_path):
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    systemctl = bindir / 'systemctl'
    systemctl.write_text('''#!/usr/bin/env bash
set -eu
test "$1" = --user
shift
case "$1" in
  is-active) test -f "$TEST_ROOT/$3.active" ;;
  show)
    if test -f "$TEST_ROOT/systemd-unavailable"; then exit 1; fi
    if test -f "$TEST_ROOT/$2.active"; then echo active
    elif test -f "$TEST_ROOT/$2.failed"; then echo failed
    else echo inactive; fi ;;
  start) touch "$TEST_ROOT/$2.active" ;;
  stop) rm "$TEST_ROOT/$2.active" ;;
  *) exit 2 ;;
esac
''')
    ros2 = bindir / 'ros2'
    ros2.write_text('''#!/usr/bin/env bash
set -eu
test "$1 $2 $3 $4" = 'run nav2_map_server map_saver_cli -f'
if test -f "$TEST_ROOT/save-fails"; then
  echo 'map save failed' >&2
  exit 1
fi
printf 'image: map.pgm\\n' > "$5.yaml"
printf 'P5\\n' > "$5.pgm"
''')
    for executable in (systemctl, ros2):
        executable.chmod(0o755)
    setup = tmp_path / 'setup.bash'
    setup.write_text(':\n')
    env = dict(os.environ, HOME=str(tmp_path), TEST_ROOT=str(tmp_path),
               XDG_RUNTIME_DIR=str(tmp_path),
               IIR_ROS_SETUP=str(setup), IIR_ROS_WS_SETUP=str(setup),
               PATH=str(bindir) + os.pathsep + os.environ['PATH'])
    return tmp_path, env


def run_control(env, action):
    return subprocess.run(['bash', str(CONTROL), action], env=env,
                          text=True, capture_output=True, timeout=10)


def test_start_is_rejected_while_navigation_runs(mapping_env):
    root, env = mapping_env
    (root / 'iir-nav.service.active').touch()
    result = run_control(env, 'start')
    assert result.returncode != 0
    assert '导航' in result.stderr
    assert not (root / 'iir-mapping.service.active').exists()


def test_start_and_status_report_service_state(mapping_env):
    root, env = mapping_env
    assert run_control(env, 'status').stdout.strip() == 'idle'
    assert run_control(env, 'start').returncode == 0
    assert (root / 'iir-mapping.service.active').exists()
    assert run_control(env, 'status').stdout.strip() == 'recording'


def test_systemd_failure_is_not_reported_as_idle(mapping_env):
    root, env = mapping_env
    (root / 'systemd-unavailable').touch()
    result = run_control(env, 'status')
    assert result.returncode != 0
    assert result.stdout.strip() != 'idle'


def test_stop_saves_a_new_map_before_stopping(mapping_env):
    root, env = mapping_env
    old = root / 'maps' / 'existing' / 'map.yaml'
    old.parent.mkdir(parents=True)
    old.write_text('old map')
    (root / 'iir-mapping.service.active').touch()
    result = run_control(env, 'stop')
    assert result.returncode == 0, result.stderr
    saved = Path(result.stdout.strip())
    assert saved.is_file() and saved != old
    assert saved.with_suffix('.pgm').is_file()
    assert old.read_text() == 'old map'
    assert not (root / 'iir-mapping.service.active').exists()


def test_save_failure_keeps_recording_running(mapping_env):
    root, env = mapping_env
    (root / 'iir-mapping.service.active').touch()
    (root / 'save-fails').touch()
    result = run_control(env, 'stop')
    assert result.returncode != 0
    assert 'map save failed' in result.stderr
    assert (root / 'iir-mapping.service.active').exists()


def test_stop_when_not_recording_does_not_create_map(mapping_env):
    root, env = mapping_env
    result = run_control(env, 'stop')
    assert result.returncode != 0
    assert not (root / 'maps').exists()
