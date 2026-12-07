import json
import os
import shutil
import subprocess
import unittest
from pathlib import Path

DEPLOY = Path(__file__).resolve().parents[1]
CADDY_BIN = os.environ.get('CADDY_BIN') or shutil.which('caddy')


class IntegrationContractTest(unittest.TestCase):
    """Verify the single HTTPS entry point and service dependency contract.
    验证单一 HTTPS 入口与 systemd 服务依赖契约。
    """

    def test_caddy_proxies_all_public_prefixes(self):
        text = (DEPLOY / 'Caddyfile').read_text(encoding='utf-8')
        for token in ('/api/inspection/*', '/ws/inspection*', '/captures/*',
                      '/whep/*', '/whip/*', '127.0.0.1:8089', '127.0.0.1:8889',
                      '127.0.0.1:8088'):
            self.assertIn(token, text)

    @unittest.skipUnless(CADDY_BIN, 'Caddy executable required')
    def test_capture_media_route_reaches_gateway(self):
        """Route the Gateway's returned image URLs through the public entry.
        将网关返回的图片 URL 通过公共入口转发至网关。
        """
        env = dict(os.environ, IIR_LAN_DOMAIN='127.0.0.1',
                   IIR_TLS_CERT='/tmp/wp4-test.crt', IIR_TLS_KEY='/tmp/wp4-test.key')
        result = subprocess.run(
            [CADDY_BIN, 'adapt', '--adapter', 'caddyfile',
             '--config', str(DEPLOY / 'Caddyfile')],
            env=env, check=True, capture_output=True, text=True)
        config = json.loads(result.stdout)

        def media_upstreams(value):
            if isinstance(value, dict):
                if any(isinstance(match, dict) and '/media/*' in match.get('path', [])
                       for match in value.get('match', [])):
                    return [value]
                return [item for child in value.values()
                        for item in media_upstreams(child)]
            if isinstance(value, list):
                return [item for child in value for item in media_upstreams(child)]
            return []

        routes = media_upstreams(config)
        self.assertEqual(len(routes), 2)
        for route in routes:
            self.assertIn('127.0.0.1:8089', json.dumps(route['handle']))

    def test_target_includes_gateway_and_vision(self):
        target = (DEPLOY / 'systemd/iir.target').read_text(encoding='utf-8')
        self.assertIn('iir-gateway.service', target)
        self.assertIn('iir-vision-rknn.service', target)

    def test_new_services_exist_and_are_loopback_safe(self):
        gateway = (DEPLOY / 'systemd/iir-gateway.service').read_text(encoding='utf-8')
        vision = (DEPLOY / 'systemd/iir-vision-rknn.service').read_text(encoding='utf-8')
        self.assertIn('OPI_GATEWAY_HOST=127.0.0.1', gateway)
        self.assertIn('OPI_GATEWAY_BACKEND=ros', gateway)
        self.assertIn('run-vision.sh', vision)

    def test_gateway_sources_ros_for_real_ota_telemetry(self):
        """The Gateway must load ROS before subscribing to OTA state topics.
        Gateway 必须先加载 ROS，才能订阅 OTA 状态话题。
        """
        gateway = (DEPLOY / 'systemd/iir-gateway.service').read_text(encoding='utf-8')
        script = (DEPLOY / 'run-gateway.sh').read_text(encoding='utf-8')
        self.assertIn('run-gateway.sh', gateway)
        self.assertIn('source "$IIR_ROS_SETUP"', script)
        self.assertIn('source "$IIR_ROS_WS_SETUP"', script)
        self.assertIn('exec "$IIR_PYTHON" -m app', script)

    def test_units_do_not_expand_env_in_working_directory(self):
        """systemd requires a literal absolute WorkingDirectory.
        systemd 要求 WorkingDirectory 是字面绝对路径，不能使用 ${...}。
        """
        for name in ('iir-gateway.service', 'iir-ota-agent.service'):
            text = (DEPLOY / 'systemd' / name).read_text(encoding='utf-8')
            for line in text.splitlines():
                if line.startswith('WorkingDirectory='):
                    value = line.split('=', 1)[1]
                    self.assertTrue(value.startswith('/'), (name, value))
                    self.assertNotIn('$', value, (name, value))

    def test_user_units_do_not_require_system_network_online(self):
        """User units cannot depend on the missing network-online.target.
        用户级 unit 不能依赖用户管理器中不存在的 network-online.target。
        """
        for name in ('iir-gateway.service', 'iir-ota-agent.service'):
            text = (DEPLOY / 'systemd' / name).read_text(encoding='utf-8')
            self.assertNotIn('Requires=network-online.target', text, name)
            self.assertNotIn('Wants=network-online.target', text, name)

    def test_ota_agent_is_a_user_unit_independent_from_iir_target(self):
        """OTA must not use User= or SupplementaryGroups= in the user manager.
        OTA 在用户管理器中不能使用 User= 或 SupplementaryGroups=。
        """
        text = (DEPLOY / 'systemd/iir-ota-agent.service').read_text(encoding='utf-8')
        active = [line.strip() for line in text.splitlines()
                  if line.strip() and not line.strip().startswith('#')]
        self.assertFalse(any(line.startswith('User=') for line in active))
        self.assertFalse(any(line.startswith('SupplementaryGroups=') for line in active))
        self.assertFalse(any(line.startswith('PartOf=iir.target') for line in active))
        self.assertIn('WantedBy=default.target', active)

    def test_service_launchers_change_into_source_directories(self):
        """Launchers, not systemd, own the env-dependent working directory.
        工作目录依赖环境变量，由启动脚本负责切换而不是 systemd。
        """
        gateway_unit = (DEPLOY / 'systemd/iir-gateway.service').read_text(encoding='utf-8')
        ota_unit = (DEPLOY / 'systemd/iir-ota-agent.service').read_text(encoding='utf-8')
        gateway = (DEPLOY / 'run-gateway.sh').read_text(encoding='utf-8')
        ota = (DEPLOY / 'run-ota-agent.sh').read_text(encoding='utf-8')
        self.assertIn('run-gateway.sh', gateway_unit)
        self.assertIn('run-ota-agent.sh', ota_unit)
        self.assertIn('cd "$root/Master/Gateway"', gateway)
        self.assertIn('cd "$root/Master/OTA"', ota)
        self.assertIn('exec "$IIR_PYTHON" -m app', gateway)
        self.assertIn('exec "$IIR_PYTHON" -m app', ota)

    def test_port_map_covers_control_inspection_and_media(self):
        text = (DEPLOY / 'PORT_MAP.md').read_text(encoding='utf-8')
        for token in ('8088', '8089', '8889', '8095', '/api/inspection', '/ws/inspection'):
            self.assertIn(token, text)


if __name__ == '__main__':
    unittest.main()
