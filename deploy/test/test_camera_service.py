"""Check that camera capture is independent of navigation and mapping."""

import os
from pathlib import Path
import subprocess
import sys
import types
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[2]
DEPLOY = ROOT / 'deploy'
LAUNCH = ROOT / 'Master/ROS/ros2_ws/src/opi_robot/launch'


def launch_nodes(path):
    """Load the launch description without requiring ROS on the test host."""
    import runpy

    class Node:
        def __init__(self, **kwargs):
            self.__dict__.update(kwargs)

    launch = types.ModuleType('launch')
    launch.LaunchDescription = list
    actions = types.ModuleType('launch.actions')
    actions.DeclareLaunchArgument = lambda *args, **kwargs: None
    conditions = types.ModuleType('launch.conditions')
    conditions.IfCondition = lambda arg: arg
    substitutions = types.ModuleType('launch.substitutions')
    substitutions.LaunchConfiguration = lambda arg: arg
    ros_actions = types.ModuleType('launch_ros.actions')
    ros_actions.Node = Node
    ros_params = types.ModuleType('launch_ros.parameter_descriptions')
    ros_params.ParameterValue = lambda value, **kwargs: value
    modules = {'launch': launch, 'launch.actions': actions,
               'launch.conditions': conditions, 'launch.substitutions': substitutions,
               'launch_ros': types.ModuleType('launch_ros'), 'launch_ros.actions': ros_actions,
               'launch_ros.parameter_descriptions': ros_params}
    with patch.dict(sys.modules, modules):
        description = runpy.run_path(str(path))['generate_launch_description']()
    return [item for item in description if isinstance(item, Node)]


def test_camera_capture_and_mount_tf_are_owned_only_by_camera_launch():
    navigation = launch_nodes(LAUNCH / 'robot.launch.py')
    camera = launch_nodes(LAUNCH / 'camera.launch.py')
    assert not any(n.executable == 'camera_node' for n in navigation)
    assert not any(getattr(n, 'name', '') in ('camera_mount_tf', 'camera_optical_tf')
                   for n in navigation)
    capture = [n for n in camera if n.executable == 'camera_node']
    assert len(capture) == 1
    assert capture[0].parameters[0]['device'] == 'video_device'
    assert capture[0].parameters[0]['frame_id'] == 'camera_link'
    mounts = [n for n in camera if getattr(n, 'name', '') == 'camera_mount_tf']
    assert len(mounts) == 1
    assert '--child-frame-id' in mounts[0].arguments
    assert 'camera_link' in mounts[0].arguments
    assert mounts[0].arguments[mounts[0].arguments.index('--x') + 1] == 'camera_x'
    optical = [n for n in camera if getattr(n, 'name', '') == 'camera_optical_tf']
    assert len(optical) == 1
    assert optical[0].condition == 'enable_camera_optical_tf'


def test_camera_launcher_forwards_device_and_dimensions(tmp_path):
    ros2 = tmp_path / 'ros2'
    ros2.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
    ros2.chmod(0o755)
    setup = tmp_path / 'setup'
    setup.write_text(':\n')
    env = os.environ | {'PATH': str(tmp_path) + os.pathsep + os.environ['PATH'],
                        'IIR_ROS_SETUP': str(setup), 'IIR_ROS_WS_SETUP': str(setup),
                        'IIR_CAMERA_DEVICE': 'auto', 'IIR_CAMERA_WIDTH': '1280',
                        'IIR_CAMERA_HEIGHT': '720'}
    result = subprocess.run(['bash', str(DEPLOY / 'run-camera.sh')], env=env,
                            capture_output=True, text=True, check=True)
    assert result.stdout.splitlines() == ['launch', 'opi_robot', 'camera.launch.py',
                                         'video_device:=auto', 'width:=1280', 'height:=720']


def test_camera_bridge_launcher_preserves_ros_and_shared_imports(tmp_path):
    setup = tmp_path / 'setup'
    setup.write_text('export PYTHONPATH=ros-overlay\n', encoding='utf-8')
    interpreter = tmp_path / 'interpreter'
    interpreter.write_text(
        '#!/bin/sh\n'
        'printf "%s\n" "$1" "${PYTHONPATH##*:}"\n'
        'test "${PYTHONPATH%:*}" -ef "$IIR_DEPLOY_DIR/../Master"\n',
        encoding='utf-8',
    )
    interpreter.chmod(0o755)
    env = os.environ | {'IIR_DEPLOY_DIR': DEPLOY.as_posix(), 'IIR_PYTHON': interpreter.as_posix(),
                        'IIR_ROS_SETUP': setup.as_posix(), 'IIR_ROS_WS_SETUP': setup.as_posix()}
    result = subprocess.run(['bash', str(DEPLOY / 'run-camera-bridge.sh')], env=env,
                            capture_output=True, text=True, check=True)
    script, overlay = result.stdout.splitlines()
    assert Path(script) == DEPLOY / 'camera_rtsp_bridge.py'
    assert overlay == 'ros-overlay'


def test_camera_service_starts_with_target_without_navigation_dependency():
    unit = (DEPLOY / 'systemd/iir-camera.service').read_text()
    target = (DEPLOY / 'systemd/iir.target').read_text()
    wants = next(line for line in target.splitlines() if line.startswith('Wants='))
    assert 'EnvironmentFile=%h/.config/iir/wp5.env' in unit
    assert 'run-camera.sh' in unit
    assert 'PartOf=iir.target' in unit
    assert 'iir-nav.service' not in unit
    assert 'iir-camera.service' in wants.removeprefix('Wants=').split()
