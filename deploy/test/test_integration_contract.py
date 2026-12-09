import unittest
from pathlib import Path

DEPLOY = Path(__file__).resolve().parents[1]


class IntegrationContractTest(unittest.TestCase):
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

    def test_units_use_python_service_launchers(self):
        for unit, script in (
            ('iir-gateway.service', 'run-gateway.sh'),
            ('iir-ota-agent.service', 'run-ota-agent.sh'),
            ('iir-ble-prov.service', 'run-ble-prov.sh'),
        ):
            with self.subTest(unit=unit):
                text = (DEPLOY / 'systemd' / unit).read_text(encoding='utf-8')
                self.assertIn(f'ExecStart=/usr/bin/env ${{IIR_DEPLOY_DIR}}/{script}', text)

    def test_port_map_covers_control_inspection_and_media(self):
        text = (DEPLOY / 'PORT_MAP.md').read_text(encoding='utf-8')
        for token in ('8088', '8089', '8889', '8095', '/api/inspection', '/ws/inspection'):
            self.assertIn(token, text)


if __name__ == '__main__':
    unittest.main()
