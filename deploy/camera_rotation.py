"""Camera rotation and publish-URL helpers for the RTSP bridge.

Pure standard-library helpers (no rclpy) so they can be unit-tested and reused
by the bridge when building the encoder command from persisted preferences.

相机旋转与推流地址辅助函数。纯标准库实现（无 rclpy 依赖），便于单测，并在
构建编码命令时被相机桥复用。
"""

import json

VALID_ROTATIONS = (0, 90, 180, 270)
DEFAULT_ROTATION = 180
DEFAULT_PUBLISH_URL = 'rtsp://127.0.0.1:8554/camera'


def normalize_rotation(deg):
    """Normalize any value to a supported rotation, defaulting to 180.
    将任意值归一为受支持的旋转角度，默认 180。
    """
    try:
        value = int(deg)
    except (TypeError, ValueError):
        return DEFAULT_ROTATION
    return value if value in VALID_ROTATIONS else DEFAULT_ROTATION


def ffmpeg_filter_args(deg):
    """Return ffmpeg filter args that rotate the source by ``deg`` degrees.
    返回按 ``deg`` 度旋转源的 ffmpeg 滤镜参数。
    """
    rotation = normalize_rotation(deg)
    if rotation == 0:
        return []
    if rotation == 90:
        return ['-vf', 'transpose=1']
    if rotation == 180:
        return ['-vf', 'hflip,vflip']
    return ['-vf', 'transpose=2']


def gst_flip_args(deg):
    """Return gstreamer videoflip element args for ``deg`` degrees.
    返回对应 ``deg`` 度的 gstreamer videoflip 元件参数。
    """
    rotation = normalize_rotation(deg)
    if rotation == 0:
        return []
    if rotation == 90:
        return ['videoflip', 'method=clockwise']
    if rotation == 180:
        return ['videoflip', 'method=rotate-180']
    return ['videoflip', 'method=counterclockwise']


def resolve_publish_url(prefs_url, default=DEFAULT_PUBLISH_URL):
    """Resolve the publish URL; blank/whitespace falls back to ``default``.
    解析推流地址；空或空白时回退 ``default``。
    """
    if not isinstance(prefs_url, str):
        return default
    trimmed = prefs_url.strip()
    return trimmed if trimmed else default


def load_prefs(path):
    """Load the preference JSON; missing/unparsable data yields ``{}``.
    加载偏好 JSON；缺失或解析失败时返回 ``{}``，不抛异常。
    """
    try:
        with open(path, encoding='utf-8') as handle:
            data = json.load(handle)
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}