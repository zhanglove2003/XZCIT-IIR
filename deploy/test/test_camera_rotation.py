"""Camera rotation helpers and persisted settings at bridge startup.

These cover normalize/ffmpeg/gstreamer rotation mapping and publish-URL
resolution without requiring rclpy/ffmpeg.

camera_rotation.py 纯函数单元测试：旋转归一化、ffmpeg/gstreamer 旋转映射、
推流地址解析，全程无需 rclpy/ffmpeg。
"""

import json
import runpy
import signal
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'deploy'))

from camera_rotation import (  # noqa: E402
    DEFAULT_PUBLISH_URL,
    DEFAULT_ROTATION,
    VALID_ROTATIONS,
    ffmpeg_filter_args,
    gst_flip_args,
    normalize_rotation,
    resolve_publish_url,
)


def test_defaults_constants():
    assert DEFAULT_ROTATION == 180
    assert DEFAULT_PUBLISH_URL == 'rtsp://127.0.0.1:8554/camera'
    assert VALID_ROTATIONS == (0, 90, 180, 270)


def test_normalize_rotation_accepts_supported_values():
    for deg in VALID_ROTATIONS:
        assert normalize_rotation(deg) == deg
    # Numeric strings and integer-valued floats coerce through int().
    assert normalize_rotation('90') == 90
    assert normalize_rotation(180.0) == 180


def test_normalize_rotation_defaults_on_invalid():
    assert normalize_rotation(45) == DEFAULT_ROTATION
    assert normalize_rotation(360) == DEFAULT_ROTATION
    assert normalize_rotation(-90) == DEFAULT_ROTATION
    assert normalize_rotation('abc') == DEFAULT_ROTATION
    assert normalize_rotation(None) == DEFAULT_ROTATION


@pytest.mark.parametrize('value', [float('inf'), float('-inf'), float('nan')])
def test_nonfinite_rotation_uses_both_default_encoder_transforms(value):
    assert ffmpeg_filter_args(value) == ['-vf', 'hflip,vflip']
    assert gst_flip_args(value) == ['videoflip', 'method=rotate-180']


@pytest.mark.parametrize(
    'deg,expected',
    [
        (0, []),
        (90, ['-vf', 'transpose=1']),
        (180, ['-vf', 'hflip,vflip']),
        (270, ['-vf', 'transpose=2']),
        # Invalid inputs normalize to 180.
        (45, ['-vf', 'hflip,vflip']),
        ('bad', ['-vf', 'hflip,vflip']),
    ],
)
def test_ffmpeg_filter_args(deg, expected):
    assert ffmpeg_filter_args(deg) == expected


@pytest.mark.parametrize(
    'deg,expected',
    [
        (0, []),
        (90, ['videoflip', 'method=clockwise']),
        (180, ['videoflip', 'method=rotate-180']),
        (270, ['videoflip', 'method=counterclockwise']),
        (45, ['videoflip', 'method=rotate-180']),
        (None, ['videoflip', 'method=rotate-180']),
    ],
)
def test_gst_flip_args(deg, expected):
    assert gst_flip_args(deg) == expected


@pytest.mark.parametrize(
    'name,ffmpeg_args,gst_args',
    [
        ('default', ['-vf', 'hflip,vflip'], ['videoflip', 'method=rotate-180']),
        ('updated', ['-vf', 'transpose=1'], ['videoflip', 'method=clockwise']),
    ],
)
def test_camera_uses_persisted_rotation_and_publish_url(monkeypatch, name, ffmpeg_args, gst_args):
    class Node:
        def __init__(self, name):
            pass

        def create_subscription(self, *args):
            return object()

    modules = {
        'rclpy': SimpleNamespace(),
        'rclpy.node': SimpleNamespace(Node=Node),
        'rclpy.qos': SimpleNamespace(QoSProfile=SimpleNamespace,
                                     HistoryPolicy=SimpleNamespace(KEEP_LAST=1),
                                     ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1)),
        'sensor_msgs.msg': SimpleNamespace(CompressedImage=object),
    }
    for module, stub in modules.items():
        monkeypatch.setitem(sys.modules, module, stub)
    monkeypatch.syspath_prepend(str(ROOT / 'Master'))
    monkeypatch.setattr(signal, 'signal', lambda *_: None)
    fixture = ROOT / 'Master/Web-Next/deploy/fixtures/robot-prefs' / f'{name}.json'
    monkeypatch.setenv('IIR_PREFS_FILE', str(fixture))
    bridge = runpy.run_path(str(ROOT / 'deploy/camera_rtsp_bridge.py'))['CameraRtspBridge']
    prefs = json.loads(fixture.read_text(encoding='utf-8'))
    url = prefs['rtsp_publish_url'] or DEFAULT_PUBLISH_URL

    monkeypatch.setenv('IIR_CAMERA_ENCODER', 'software')
    software = bridge().encoder_command
    assert software[0] == 'ffmpeg'
    filter_start = software.index('-vf')
    assert software[filter_start:filter_start + len(ffmpeg_args)] == ffmpeg_args
    assert software[-1] == url

    monkeypatch.setenv('IIR_CAMERA_ENCODER', 'rockchip')
    rockchip = bridge().encoder_command
    assert rockchip[0] == 'gst-launch-1.0'
    flip_start = rockchip.index('videoflip')
    assert rockchip[flip_start:flip_start + len(gst_args)] == gst_args
    assert rockchip[-1] == f'location={url}'


def test_resolve_publish_url():
    assert resolve_publish_url('rtsp://cam:8554/x') == 'rtsp://cam:8554/x'
    assert resolve_publish_url('  rtsp://h  ') == 'rtsp://h'
    assert resolve_publish_url('') == DEFAULT_PUBLISH_URL
    assert resolve_publish_url('   ') == DEFAULT_PUBLISH_URL
    assert resolve_publish_url(None) == DEFAULT_PUBLISH_URL
    assert resolve_publish_url('', default='rtsp://custom') == 'rtsp://custom'
