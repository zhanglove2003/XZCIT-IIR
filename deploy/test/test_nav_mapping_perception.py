"""Exercise the shared perception commands through both deployed entry points.
通过两个生产启动入口验证共用的感知命令。
"""

import os
import shlex
import subprocess
from pathlib import Path

import pytest


DEPLOY = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('stack', ['nav', 'mapping'])
@pytest.mark.parametrize('override', [False, True])
def test_perception_command_arguments(tmp_path, stack, override):
    bin_dir = tmp_path / 'bin'
    bin_dir.mkdir()
    for name, body in {
        'ros2': "IFS=$'\\x1f'\n"
                'printf "%s\\n" "$*" >> "$COMMAND_LOG"\n'
                'if [[ $1 = topic ]]; then exit 0; fi\n'
                'if [[ $2 = opi_robot ]]; then sleep 1.5; else exec sleep 6; fi\n',
        'flock': '[[ "$*" = "-n 9" ]]\n',
        'systemd-notify': '[[ "$*" = "--ready" ]]\n',
    }.items():
        executable = bin_dir / name
        executable.write_text(f'#!/usr/bin/env bash\n{body}', encoding='utf-8', newline='\n')
        executable.chmod(0o755)

    log = tmp_path / 'commands.log'
    setup = tmp_path / 'setup.sh'
    ekf = (DEPLOY.parent / 'Master/ROS/config/ekf.yaml').as_posix()
    if os.name == 'nt':
        ekf = subprocess.check_output(['bash', '-c', 'cygpath -u "$1"', 'iir-test', ekf],
                                      encoding='utf-8').strip()
    geometry = ('0.2', '0.2', '-0.08')
    setup.write_text(':\n', encoding='utf-8', newline='\n')
    env = {key: value for key, value in os.environ.items() if not key.startswith('IIR_')}
    env.update(
        HOME=tmp_path.as_posix(), COMMAND_LOG=log.as_posix(),
        IIR_DEPLOY_DIR=DEPLOY.as_posix(), IIR_ROS_SETUP=setup.as_posix(),
        IIR_ROS_WS_SETUP=setup.as_posix(), IIR_LIDAR_PORT='/dev/null',
    )
    if override:
        custom_ekf = tmp_path / 'site ekf.yaml'
        custom_ekf.touch()
        ekf = custom_ekf.as_posix()
        geometry = ('0.31', '0.27', '-0.09')
        overrides = dict(zip(('IIR_BODY_HALF_LENGTH', 'IIR_BODY_HALF_WIDTH', 'IIR_BODY_CENTER_X'), geometry))
        overrides['IIR_EKF_PARAMS'] = ekf
        if stack == 'mapping':
            setup.write_text(''.join(f'export {key}={shlex.quote(value)}\n' for key, value in overrides.items()),
                             encoding='utf-8', newline='\n')
        else:
            env.update(overrides, IIR_NAV_ENABLE_CMD_VEL='false')

    # Bash itself constructs the POSIX PATH when run from Windows Git Bash.
    # 由 Bash 拼接 PATH，兼容 Windows Git Bash。
    result = subprocess.run(
        ['bash', '-c', 'PATH="$1:$PATH" exec bash "$2"', 'iir-test', bin_dir.as_posix(),
         (DEPLOY / f'run-{stack}.sh').as_posix()],
        env=env, capture_output=True, encoding='utf-8', timeout=10,
    )
    if stack == 'mapping':
        assert result.returncode == 1
        assert '地图录入进程意外退出' in result.stderr
    else:
        assert result.returncode == 0, result.stderr

    calls = [line.split('\x1f') for line in log.read_text(encoding='utf-8').splitlines()]
    enable = 'true' if stack == 'nav' and not override else 'false'
    half_length, half_width, center_x = geometry
    assert ['launch', 'opi_robot', 'robot.launch.py', 'lidar_port:=/dev/null', f'enable_cmd_vel:={enable}',
            f'body_half_length:={half_length}', f'body_half_width:={half_width}', f'body_center_x:={center_x}'] in calls
    assert ('run tf2_ros static_transform_publisher --x 0.105 --y 0 --z 0.25 --qx 0 --qy 0 --qz 0 --qw 1'
            ' --frame-id base_link --child-frame-id laser').split() in calls
    assert ['run', 'robot_localization', 'ekf_node', '--ros-args', '-r', '__node:=ekf_filter_node',
            '--params-file', ekf] in calls
