#!/usr/bin/env python3
"""Bridge the unified camera pipeline into the MediaMTX camera path.

The node subscribes to /image_raw/compressed and feeds an encoder process that
encodes H.264 and pushes RTSP to the loopback MediaMTX camera path, so the
browser pulls video through MediaMTX WHEP while the capture device stays
owned by the single unified pipeline.

把统一相机管道接入 MediaMTX camera 路径。节点订阅 /image_raw/compressed，
喂给编码子进程转为 H.264 并向本机 MediaMTX camera 路径推送 RTSP；
浏览器经 MediaMTX WHEP 拉流，采集设备仍归唯一统一管道所有。
"""

import os
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

from camera_rotation import (
    ffmpeg_filter_args, gst_flip_args, normalize_rotation, resolve_publish_url)
from iir_common.robot_preferences import DEFAULT_PREFS_PATH, load_prefs

TOPIC = '/image_raw/compressed'

# Preference SSOT path shared with the Rust Web-Next backend.
# 与 Rust Web-Next 后端共用的偏好 SSOT 路径。
PREFS_PATH = os.environ.get('IIR_PREFS_FILE', DEFAULT_PREFS_PATH)

# Throttle: the bridge feeds 10 fps regardless of the camera publish rate.
# 限速：无论相机发布频率如何，桥固定按 10 fps 喂帧。
FRAME_INTERVAL = 0.1

def _build_encoder_commands(rotation, url):
    """Build encoder commands with source-side rotation and publish URL.
    依据源头旋转与推流地址构建编码命令。
    """
    gst_flip = gst_flip_args(rotation)
    gst_parts = (['!'] + gst_flip) if gst_flip else []
    return {
        'software': [
            'ffmpeg', '-nostdin', '-hide_banner', '-loglevel', 'error',
            '-framerate', '10', '-f', 'mjpeg', '-fflags', 'nobuffer', '-i', 'pipe:0',
            *ffmpeg_filter_args(rotation),
            '-c:v', 'libx264', '-preset', 'veryfast', '-tune', 'zerolatency',
            '-pix_fmt', 'yuv420p', '-g', '10', '-r', '10',
            '-an', '-f', 'rtsp', '-rtsp_transport', 'tcp', url,
        ],
        'rockchip': [
            'gst-launch-1.0', '-q', 'fdsrc', 'fd=0', 'do-timestamp=true',
            # Set the JPEG feed rate before the parser negotiates its output caps.
            # 在 JPEG 解析器协商输出格式前声明输入帧率。
            # Decode the camera's 4:2:2 MJPEG in software; its frames do not
            # produce output with this board's MPP JPEG decoder. H.264 stays on MPP.
            # 当前相机的 4:2:2 MJPEG 无法由本机 MPP 解码器输出；H.264 编码仍使用 MPP。
            '!', 'image/jpeg,framerate=10/1', '!', 'jpegparse', '!', 'jpegdec',
            '!', 'videoconvert', '!', 'video/x-raw,format=NV12',
            *gst_parts,
            '!', 'mpph264enc', 'profile=baseline', 'gop=10', 'bps=1600000',
            '!', 'h264parse', '!', 'rtspclientsink', 'protocols=tcp',
            f'location={url}',
        ],
    }

# The unified camera node publishes with BEST_EFFORT reliability, so a default
# (RELIABLE) subscription never matches and receives no frames; video tolerates
# loss, hence BEST_EFFORT with depth 1 keeps only the freshest frame.
# 统一相机节点以 BEST_EFFORT 可靠性发布，默认（RELIABLE）订阅无法匹配、收不到帧；
# 视频容忍丢帧，故用 BEST_EFFORT 且深度 1，只保留最新一帧。
SUB_QOS = QoSProfile(
    depth=1,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.BEST_EFFORT,
)


class CameraRtspBridge(Node):
    """Feed throttled JPEG frames to an RTSP publisher child.
    把限速后的 JPEG 帧喂给 RTSP 发布子进程。
    """

    def __init__(self):
        super().__init__('camera_rtsp_bridge')
        prefs = load_prefs(PREFS_PATH)
        rotation = normalize_rotation(prefs.get('camera_rotation_deg', 180))
        url = resolve_publish_url(prefs.get('rtsp_publish_url', ''))
        commands = _build_encoder_commands(rotation, url)
        encoder = os.environ.get('IIR_CAMERA_ENCODER', 'software')
        if encoder not in commands:
            raise ValueError(f'Unsupported IIR_CAMERA_ENCODER: {encoder}')
        self.encoder_command = commands[encoder]
        self.proc = None
        self.last = 0.0
        self.stopping = False
        self.sub = self.create_subscription(CompressedImage, TOPIC, self.on_frame, SUB_QOS)
        # systemd stops with SIGTERM; raising out of a signal handler can leave
        # rclpy's spin blocked in native code, which makes stop/restart hang.
        # Set a flag instead and let the bounded spin loop below observe it.
        # systemd 以 SIGTERM 停止；从信号处理器里抛异常可能让 rclpy 的 spin 卡在
        # 原生代码中，导致停止/重启挂住。改为置标志位，由下方带超时的 spin 循环观察。
        signal.signal(signal.SIGTERM, self._on_term)

    def _on_term(self, *_):
        self.stopping = True

    def _spawn(self):
        self.proc = subprocess.Popen(
            self.encoder_command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL)

    def on_frame(self, msg):
        now = time.monotonic()
        if now - self.last < FRAME_INTERVAL:
            return
        self.last = now
        if self.proc is None or self.proc.poll() is not None:
            self._spawn()
        try:
            self.proc.stdin.write(msg.data)
            self.proc.stdin.flush()
        except (BrokenPipeError, ValueError, OSError):
            # The encoder exited; respawn on the next frame.
            # 编码子进程已退出；下一帧时重新拉起。
            self.proc = None

    def run(self):
        # Bounded spin so the SIGTERM flag is polled within 200 ms.
        # 带超时的 spin，使 SIGTERM 标志位在 200 ms 内被轮询到。
        while rclpy.ok() and not self.stopping:
            rclpy.spin_once(self, timeout_sec=0.2)


def main():
    rclpy.init()
    bridge = CameraRtspBridge()
    try:
        bridge.run()
    finally:
        if bridge.proc is not None and bridge.proc.poll() is None:
            bridge.proc.stdin.close()
            bridge.proc.terminate()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
