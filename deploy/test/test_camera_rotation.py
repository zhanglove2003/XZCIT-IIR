"""Unit tests for the pure camera rotation helpers in camera_rotation.py.

These cover normalize/ffmpeg/gstreamer rotation mapping and publish-URL
resolution without requiring rclpy/ffmpeg.

camera_rotation.py 纯函数单元测试：旋转归一化、ffmpeg/gstreamer 旋转映射、
推流地址解析，全程无需 rclpy/ffmpeg。
"""

import os
import sys

import pytest

# Import the module under deploy/ regardless of the pytest invocation root.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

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


def test_resolve_publish_url():
    assert resolve_publish_url('rtsp://cam:8554/x') == 'rtsp://cam:8554/x'
    assert resolve_publish_url('  rtsp://h  ') == 'rtsp://h'
    assert resolve_publish_url('') == DEFAULT_PUBLISH_URL
    assert resolve_publish_url('   ') == DEFAULT_PUBLISH_URL
    assert resolve_publish_url(None) == DEFAULT_PUBLISH_URL
    assert resolve_publish_url('', default='rtsp://custom') == 'rtsp://custom'
