import os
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


def unused_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


class Backend(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header('Content-Length', str(len(self.path.encode())))
        self.end_headers()
        self.wfile.write(self.path.encode())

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
        root = Path(cls.tmp.name)
        cls.cert, cls.key = root / 'cert.pem', root / 'key.pem'
        subprocess.run([
            'openssl', 'req', '-x509', '-newkey', 'rsa:2048', '-nodes',
            '-days', '1', '-subj', '/CN=localhost',
            '-addext', 'subjectAltName=DNS:localhost,IP:127.0.0.1',
            '-keyout', str(cls.key), '-out', str(cls.cert),
        ], check=True, capture_output=True)
        cls.backend = ThreadingHTTPServer(('127.0.0.1', 0), Backend)
        cls.thread = threading.Thread(target=cls.backend.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.backend.shutdown()
        cls.backend.server_close()
        cls.thread.join()
        cls.tmp.cleanup()

    def start_caddy(self, force):
        http_port, https_port = unused_port(), unused_port()
        backend_port = self.backend.server_port
        text = CADDYFILE.read_text()
        text = text.replace('{\n', '{\n    admin off\n', 1)
        text = text.replace('http://:8080 {', f'http://127.0.0.1:{http_port} {{')
        for port in ('8088', '8089', '8090', '8889'):
            text = text.replace(f'127.0.0.1:{port}', f'127.0.0.1:{backend_port}')
        config = Path(self.tmp.name) / 'Caddyfile'
        config.write_text(text)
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

    def test_http_and_https_reach_same_routes(self):
        http_port, https_port = self.start_caddy('0')
        opener = urllib.request.build_opener(
            urllib.request.ProxyHandler({}),
            urllib.request.HTTPSHandler(context=ssl.create_default_context(cafile=str(self.cert))))
        for base in (f'http://127.0.0.1:{http_port}', f'https://localhost:{https_port}'):
            for path, expected in (('/', '/'), ('/api/ota/status', '/api/ota/status'),
                                   ('/api/inspection/history', '/api/inspection/history'),
                                   ('/whep/camera', '/camera')):
                with self.subTest(base=base, path=path):
                    with opener.open(base + path, timeout=3) as response:
                        self.assertEqual(response.read().decode(), expected)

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
