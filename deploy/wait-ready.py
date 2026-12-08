#!/usr/bin/env python3
import json
import os
import socket
import sys
import time
import urllib.error
import urllib.request

target = sys.argv[1]
ports = {'rtsp': 8554, 'webrtc': 8889, 'web': 8088, 'gateway': 8089}
deadline = time.monotonic() + 10
while time.monotonic() < deadline:
    try:
        if target == 'audio':
            request = urllib.request.Request('http://127.0.0.1:8095/status', headers={
                'Authorization': 'Bearer ' + os.environ['IIR_INTERACTION_TOKEN']})
            with urllib.request.urlopen(request, timeout=0.5) as response:
                body = json.load(response)
            if not isinstance(body, dict) or not {'available', 'owner', 'blocked', 'sos', 'sessions'} <= body.keys():
                raise ValueError('invalid audio status response')
            if body['available'] is not True or body['blocked'] is not None:
                raise ValueError('audio service is unavailable or blocked')
        elif target == 'gateway':
            with urllib.request.urlopen('http://127.0.0.1:8089/healthz', timeout=0.5) as response:
                body = json.load(response)
            if body.get('status') != 'ok':
                raise ValueError('gateway status is not ok')
            # Optional RKNN vision capture backend is only enforced when explicitly enabled.
            # 可选 RKNN 视觉抓拍后端仅在显式开启 IIR_REQUIRE_VISION_BACKEND=true 时强制校验。
            require_vision = os.environ.get('IIR_REQUIRE_VISION_BACKEND', 'false').strip().lower() == 'true'
            if require_vision and body.get('backend', {}).get('ready') is not True:
                raise ValueError('gateway backend is not ready')
        else:
            with socket.create_connection(('127.0.0.1', ports[target]), timeout=0.5):
                pass
        sys.exit(0)
    except (ConnectionError, TimeoutError, urllib.error.URLError):
        time.sleep(0.1)
raise SystemExit(f'{target} readiness timed out after 10 seconds')
