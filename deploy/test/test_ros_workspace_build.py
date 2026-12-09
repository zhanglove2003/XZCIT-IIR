"""Check the installer and fleet staging commands without ROS or network access."""

import os
from pathlib import Path
import shutil
import subprocess

import pytest


DEPLOY = Path(__file__).resolve().parents[1]


def write_command(path, body):
    path.write_text('#!/usr/bin/env bash\n' + body, encoding='utf-8', newline='\n')
    path.chmod(0o755)


@pytest.mark.parametrize('entry', ['install', 'fleet'])
def test_production_ros_build_command(entry, tmp_path):
    release = tmp_path / 'fleet release'
    tree = release / 'tree'
    deploy = tree / 'deploy'
    shutil.copytree(DEPLOY, deploy, ignore=shutil.ignore_patterns('test', '__pycache__'))
    master = tree / 'Master'
    (master / 'iir_common').mkdir(parents=True)
    workspace = master / 'ROS/ros2_ws'
    commands = tmp_path / 'bin'
    commands.mkdir()
    home = tmp_path / 'home'
    home.mkdir()
    setup = tmp_path / 'humble.bash'
    setup.write_text('export TEST_ROS_ENV=humble\n', encoding='utf-8')
    write_command(commands / 'colcon', 'printf "%s\\n" "$TEST_ROS_ENV" "$@"\nexit 86\n')
    env = os.environ | {
        'HOME': home.as_posix(),
        'TEST_COMMANDS': commands.as_posix(),
    }
    if entry == 'install':
        write_command(commands / 'id', 'echo dialout\n')
        write_command(commands / 'mediamtx', 'echo v1.11.3\n')
        write_command(commands / 'python3',
                      'if [[ $1 == -m && $2 == pip && $3 == install ]]; then\n'
                      '    printf "%s\\n" "$@" > "$TEST_PIP_ARGS"\n'
                      'fi\n')
        write_command(deploy / 'install-python-deps.sh', ':\n')
        env |= {
            'IIR_DEPLOY_DIR': deploy.as_posix(),
            'IIR_PYTHON': (commands / 'python3').as_posix(),
            'IIR_MEDIAMTX_BIN': 'mediamtx',
            'IIR_KWS_KEYWORDS': (tmp_path / 'keywords').as_posix(),
            'IIR_OTA_ROOT': tmp_path.as_posix(),
            'IIR_PIP_INDEX_URL': 'https://packages.example/simple',
            'IIR_ROS_SETUP': setup.as_posix(),
            'TEST_PIP_ARGS': (tmp_path / 'pip-args').as_posix(),
        }
        command = [str(deploy / 'install.sh')]
        expected = ['humble']
    else:
        current = tmp_path / 'current'
        underlay = current / 'Master/ROS/ros2_ws/install/setup.bash'
        underlay.parent.mkdir(parents=True)
        underlay.write_text('export TEST_ROS_ENV="$TEST_ROS_ENV+underlay"\n', encoding='utf-8')
        for path in (
            master / 'Web-Next/target/aarch64-unknown-linux-musl/release/web_next',
            release / 'rockchip/bin/gst-launch-1.0',
            current / 'third_party/caddy/caddy',
        ):
            path.parent.mkdir(parents=True)
            write_command(path, ':\n')
        # Fleet ships stage.sh outside tree/. Redirect board-only absolute paths into the fixture.
        stage = release / 'stage.sh'
        stage.write_text(
            (deploy / 'fleet_mcp/stage.sh').read_text(encoding='utf-8')
            .replace('/opt/ros/humble/setup.bash', setup.as_posix())
            .replace('/opt/iir/current/', current.as_posix() + '/'),
            encoding='utf-8', newline='\n',
        )
        command = [str(stage), release.as_posix()]
        expected = ['humble+underlay', '--log-base', (release / 'colcon-log').as_posix()]

    result = subprocess.run(
        ['bash', '-c', 'export PATH="$(cd "$TEST_COMMANDS" && pwd):$PATH"; exec bash "$@"',
         'bash', *command],
        cwd=tmp_path, env=env, capture_output=True, text=True,
    )

    assert result.returncode == 86, result.stderr
    args = result.stdout.splitlines()
    assert args[:len(expected)] == expected
    verb, base_paths, src, select, *packages, build_base, build, install_base, install = args[len(expected):]
    assert (verb, base_paths, select, build_base, install_base) == (
        'build', '--base-paths', '--packages-select', '--build-base', '--install-base',
    )
    assert packages == ['iir_interfaces', 'iir_lidar_geometry', 'c50c_odom', 'c50c_uart3', 'opi_robot',
                        'iir_vision_rknn', 'iir_interaction', 'iir_navigation']
    paths = [src, build, install]
    expected_paths = [workspace / part for part in ('src', 'build', 'install')]
    if entry == 'install':
        *pip_args, interaction = (tmp_path / 'pip-args').read_text(encoding='utf-8').splitlines()
        assert pip_args == ['-m', 'pip', 'install', '--index-url', env['IIR_PIP_INDEX_URL'], 'piper-tts']
        assert interaction.endswith('[asr]')
        paths.append(interaction.removesuffix('[asr]'))
        expected_paths.append(workspace / 'src/iir_interaction')
    if os.name == 'nt':
        # Git Bash may return /tmp/... from pwd and preserve C:/... in the fleet argument.
        paths = subprocess.check_output(
            ['bash', '-c', 'cygpath -am "$@"', 'bash', *paths], text=True,
        ).splitlines()
    assert [Path(path) for path in paths] == expected_paths
