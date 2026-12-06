#!/usr/bin/env python3
import json
import os
from pathlib import Path

password = os.environ['IIR_MEDIA_AUTH_SECRET']
upstream = os.environ['IIR_CAMERA_UPSTREAM']
if not password or (upstream and not upstream.startswith(('rtsp://', 'rtsps://'))):
    raise SystemExit('MediaMTX password is required; camera upstream must be empty or RTSP')
config = {
    'authMethod': 'internal',
    'authInternalUsers': [
        {'user': 'iir-interaction', 'pass': password, 'ips': ['127.0.0.1'],
         'permissions': [{'action': 'publish', 'path': 'platform_voice'},
                         {'action': 'read', 'path': 'robot_mic'},
                         {'action': 'read', 'path': 'camera'}]},
        {'user': 'any', 'ips': ['127.0.0.1'],
         'permissions': [{'action': 'publish', 'path': 'robot_mic'},
                         {'action': 'read', 'path': 'platform_voice'},
                         {'action': 'publish', 'path': 'camera'}]},
        {'user': 'any', 'permissions': [{'action': 'read', 'path': 'camera'}]},
    ],
    'api': False, 'rtmp': False, 'hls': False, 'srt': False,
    'rtspAddress': ':8554', 'rtspTransports': ['tcp'],
    'webrtcAddress': '127.0.0.1:8889', 'webrtcLocalUDPAddress': ':8189',
    'webrtcLocalTCPAddress': '',
    'paths': {'robot_mic': {}, 'platform_voice': {}},
}
if upstream:
    config['paths']['camera'] = {'source': upstream}
else:
    # Publish mode: the in-repo bridge (deploy/camera_rtsp_bridge.py) pushes
    # H.264 from the unified camera topic anonymously over loopback; credentials
    # must not leak into a process command line, so the publish right lives on
    # the loopback-only any user instead of a URL-embedded secret.
    # 发布模式：内置桥（deploy/camera_rtsp_bridge.py）经环回匿名推送统一相机话题的
    # H.264 流；凭据不能进进程命令行，因此发布权挂在仅环回可达的 any 用户上，
    # 而不是把密钥嵌进 URL。
    config['paths']['camera'] = {}
path = Path(os.environ['IIR_MEDIAMTX_CONFIG'])
fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
with os.fdopen(fd, 'w', encoding='utf-8') as output:
    json.dump(config, output, ensure_ascii=False, indent=2)
    output.write('\n')
os.chmod(path, 0o600)
