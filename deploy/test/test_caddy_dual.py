import os
import re
import shutil
import socket
import ssl
import subprocess
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path


CADDY_BIN = os.environ.get('CADDY_BIN') or shutil.which('caddy')
CADDYFILE = Path(__file__).resolve().parents[1] / 'Caddyfile'
UPSTREAMS = {
    '8088': 'web-next',
    '8089': 'gateway',
    '8090': 'ota',
    '8889': 'mediamtx',
}


def unused_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


class Backend(BaseHTTPRequestHandler):
    def do_GET(self):
        body = self.path.encode()
        self.send_response(200)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('X-IIR-Test-Upstream', self.server.upstream)
        self.send_header('X-IIR-Test-Method', self.command)
        self.end_headers()
        self.wfile.write(body)

    do_POST = do_GET

    def log_message(self, *args):
        pass


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


@unittest.skipUnless(CADDY_BIN and shutil.which('openssl'), 'caddy and openssl required')
class CaddyDualEntryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.tmp.cleanup)
        root = Path(cls.tmp.name)
        cls.cert, cls.key = root / 'cert.pem', root / 'key.pem'
        subprocess.run([
            'openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-nodes',
            '-days', '1', '-subj', '/CN=localhost',
            '-addext', 'subjectAltName=DNS:localhost,IP:127.0.0.1',
            '-keyout', str(cls.key), '-out', str(cls.cert),
        ], check=True, capture_output=True)
        cls.backends = {}
        for port, upstream in UPSTREAMS.items():
            backend = ThreadingHTTPServer(('127.0.0.1', 0), Backend)
            backend.upstream = upstream
            thread = threading.Thread(target=backend.serve_forever, daemon=True)
            thread.start()
            cls.addClassCleanup(cls.stop_backend, backend, thread)
            cls.backends[port] = backend

    @staticmethod
    def stop_backend(backend, thread):
        backend.shutdown()
        backend.server_close()
        thread.join()

    def start_caddy(self, force):
        http_port, https_port = unused_port(), unused_port()
        text = CADDYFILE.read_text(encoding='utf-8')
        text = text.replace('{\n', '{\n    admin off\n', 1)
        text = text.replace('http://:8080 {', f'http://127.0.0.1:{http_port} {{')
        text = re.sub(
            r'(?<=reverse_proxy 127\.0\.0\.1:)\d+\b',
            lambda match: str(self.backends[match[0]].server_port),
            text,
        )
        config = Path(self.tmp.name) / 'Caddyfile'
        config.write_text(text, encoding='utf-8')
        env = dict(os.environ, IIR_WEB_PORT=str(https_port), IIR_FORCE_HTTPS=force,
                   IIR_LAN_DOMAIN='localhost', IIR_TLS_CERT=str(self.cert),
                   IIR_TLS_KEY=str(self.key))
        proc = subprocess.Popen([CADDY_BIN, 'run', '--config', str(config),
                                 '--adapter', 'caddyfile'], env=env,
                                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                cwd=self.tmp.name)
        self.addCleanup(self.stop_caddy, proc)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                self.fail(proc.stderr.read().decode())
            try:
                with socket.create_connection(('127.0.0.1', http_port), timeout=0.1):
                    break
            except OSError:
                time.sleep(0.05)
        else:
            self.fail('Caddy did not start')
        return http_port, https_port

    @staticmethod
    def stop_caddy(proc):
        proc.terminate()
        proc.wait(timeout=5)
        proc.stderr.close()

    def test_http_and_https_reach_the_expected_upstream(self):
        http_port, https_port = self.start_caddy('0')
        opener = urllib.request.build_opener(
            urllib.request.ProxyHandler({}),
            NoRedirect(),
            urllib.request.HTTPSHandler(context=ssl.create_default_context(cafile=str(self.cert))))
        routes = (
            ('GET', '/', 'web-next', '/'),
            ('GET', '/ws', 'web-next', '/ws'),
            ('GET', '/api/ota/status', 'ota', '/api/ota/status'),
            ('POST', '/api/ota/upload', 'ota', '/api/ota/upload'),
            ('POST', '/api/ota/apply', 'ota', '/api/ota/apply'),
            ('POST', '/api/ota/rollback', 'ota', '/api/ota/rollback'),
            ('GET', '/ws/ota/progress', 'ota', '/ws/ota/progress'),
            ('GET', '/api/inspection/history', 'gateway', '/api/inspection/history'),
            ('GET', '/api/inspection/latest', 'gateway', '/api/inspection/latest'),
            ('GET', '/api/inspection/example', 'gateway', '/api/inspection/example'),
            ('POST', '/api/inspection/capture', 'gateway', '/api/inspection/capture'),
            ('GET', '/ws/inspection', 'gateway', '/ws/inspection'),
            ('GET', '/media/capture.jpg', 'gateway', '/media/capture.jpg'),
            ('GET', '/captures/capture.jpg', 'gateway', '/captures/capture.jpg'),
            ('POST', '/whep/camera', 'mediamtx', '/camera'),
            ('POST', '/whip/platform_voice', 'mediamtx', '/platform_voice'),
        )
        for base in (f'http://127.0.0.1:{http_port}', f'https://localhost:{https_port}'):
            for method, path, upstream, expected_path in routes:
                with self.subTest(base=base, method=method, path=path):
                    request = urllib.request.Request(base + path, method=method)
                    with opener.open(request, timeout=3) as response:
                        self.assertEqual(response.headers['X-IIR-Test-Upstream'], upstream)
                        self.assertEqual(response.headers['X-IIR-Test-Method'], method)
                        self.assertEqual(response.read().decode(), expected_path)

    def test_force_https_redirect_has_absolute_url(self):
        http_port, https_port = self.start_caddy('1')
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), NoRedirect())
        with self.assertRaises(urllib.error.HTTPError) as raised:
            opener.open(f'http://127.0.0.1:{http_port}/control?q=1', timeout=3)
        self.assertEqual(raised.exception.code, 308)
        self.assertEqual(raised.exception.headers['Location'],
                         f'https://localhost:{https_port}/control?q=1')


if __name__ == '__main__':
    unittest.main()
