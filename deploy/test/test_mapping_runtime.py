"""Exercise mapping startup with fake ROS processes and a real filesystem lock."""

import fcntl
import configparser
import os
from pathlib import Path
import pty
import subprocess
import time

import pytest


DEPLOY = Path(__file__).resolve().parents[1]


def test_mapping_service_requires_chassis_for_odometry():
    unit = configparser.ConfigParser(interpolation=None)
    unit.read(DEPLOY / 'systemd' / 'iir-mapping.service')
    assert 'iir-chassis.service' in unit['Unit']['Requires'].split()
    assert 'iir-chassis.service' in unit['Unit']['After'].split()


@pytest.fixture
def runtime(tmp_path):
    bindir = tmp_path / 'bin'
    bindir.mkdir()
    ros2 = bindir / 'ros2'
    ros2.write_text('''#!/usr/bin/env bash
if [ "$1" = topic ]; then
  for arg in "$@"; do
    if [ "$arg" = "${TEST_MISSING_TOPIC:-}" ]; then exit 1; fi
  done
  exit 0
fi
exec sleep 60
''')
    notify = bindir / 'systemd-notify'
    notify.write_text('#!/usr/bin/env bash\nprintf ready > "$TEST_ROOT/ready"\n')
    for executable in (ros2, notify):
        executable.chmod(0o755)
    setup = tmp_path / 'setup.bash'
    setup.write_text(':\n')
    master, slave = pty.openpty()
    env = dict(os.environ, HOME=str(tmp_path), TEST_ROOT=str(tmp_path),
               IIR_DEPLOY_DIR=str(DEPLOY), IIR_ROS_SETUP=str(setup),
               IIR_ROS_WS_SETUP=str(setup), IIR_LIDAR_PORT=os.ttyname(slave),
               PATH=str(bindir) + os.pathsep + os.environ['PATH'])
    yield tmp_path, env
    os.close(master)
    os.close(slave)


def test_mapping_waits_for_scan_odom_and_map_before_ready(runtime):
    root, env = runtime
    process = subprocess.Popen([str(DEPLOY / 'run-mapping.sh')],
                               env=env, stdout=subprocess.DEVNULL,
                               stderr=subprocess.PIPE, text=True)
    try:
        deadline = time.monotonic() + 5
        while not (root / 'ready').exists() and process.poll() is None:
            assert time.monotonic() < deadline
            time.sleep(0.02)
        assert (root / 'ready').read_text() == 'ready'
        assert process.poll() is None
    finally:
        process.terminate()
        process.communicate(timeout=5)


@pytest.mark.parametrize('topic', ['/scan', '/odom_candidate', '/map'])
def test_missing_input_fails_before_ready(runtime, topic):
    root, env = runtime
    env['TEST_MISSING_TOPIC'] = topic
    result = subprocess.run(['bash', str(DEPLOY / 'run-mapping.sh')], env=env,
                            capture_output=True, text=True, timeout=10)
    assert result.returncode != 0
    assert topic in result.stderr
    assert not (root / 'ready').exists()


@pytest.mark.parametrize('script', ['run-mapping.sh', 'run-nav.sh'])
def test_mapping_and_navigation_cannot_hold_lock_together(runtime, script):
    root, env = runtime
    lock = root / '.cache/iir/nav-mapping.lock'
    lock.parent.mkdir(parents=True)
    with lock.open('w') as held:
        fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result = subprocess.run(['bash', str(DEPLOY / script)], env=env,
                                capture_output=True, text=True, timeout=5)
    assert result.returncode != 0
    assert '建图' in result.stderr
