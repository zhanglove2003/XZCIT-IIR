import os
import sys
import unittest
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from unittest.mock import patch

import yaml

DEPLOY = Path(__file__).resolve().parents[1]
MASTER = DEPLOY.parent / 'Master'


def _load_settings(service):
    """Load a service's settings with the deployment launcher's PYTHONPATH."""
    spec = spec_from_file_location(f'{service.lower()}_settings_isolated',
                                   MASTER / service / 'app/settings.py')
    module = module_from_spec(spec)
    with patch.object(sys, 'path', [str(MASTER), *sys.path]), \
            patch.dict(sys.modules, {spec.name: module}):
        spec.loader.exec_module(module)
    return module.Settings


class OtaDeploymentContractTest(unittest.TestCase):
    """Static checks for the independent OTA agent deployment contract.
    独立 OTA 代理部署契约的静态检查。
    """

    def test_ota_agent_is_enabled_in_the_user_session_and_uses_expected_port(self):
        service = (DEPLOY / 'systemd/iir-ota-agent.service').read_text(encoding='utf-8')
        # The unit is installed under ~/.config/systemd/user, so it must use
        # default.target rather than the system multi-user.target.
        # 该 unit 安装在用户级目录，必须使用 default.target 而不是系统
        # multi-user.target。
        self.assertIn('WantedBy=default.target', service)
        self.assertIn('IIR_OTA_PORT=8090', service)

    def test_caddy_routes_ota_before_web_fallback(self):
        caddy = (DEPLOY / 'Caddyfile').read_text(encoding='utf-8')
        self.assertIn('/api/ota/*', caddy)
        self.assertIn('/ws/ota/*', caddy)
        self.assertIn('127.0.0.1:8090', caddy)
        self.assertIn('max_size 512MB', caddy)
        self.assertRegex(caddy, r'handle /student\*\s*\{\s*redir \* / 302')
        self.assertNotIn('/student/api/ota*', caddy)

    def test_ota_env_contains_flash_sequencing(self):
        env = (DEPLOY / 'wp5.env.example').read_text(encoding='utf-8')
        self.assertIn('STM32FLASH_INIT_SEQ=', env)
        self.assertIn('STM32FLASH_EXIT_SEQ=', env)
        self.assertIn('IIR_OTA_PACKAGE_DIR=', env)
        self.assertIn('IIR_ADMIN_TOKEN=', env)
        self.assertNotIn('IIR_VISION_ALLOW_LABELS=person', env)

    def test_vision_capture_does_not_load_a_model(self):
        script = (DEPLOY / 'run-vision.sh').read_text(encoding='utf-8')
        self.assertIn('backend:=passthrough', script)
        self.assertNotIn('model_file:=', script)

    def test_ci_validates_caddyfile_with_pinned_caddy_image(self):
        """CI must validate the real Caddyfile with caddy:2-alpine.
        CI 必须使用 caddy:2-alpine 校验真实 Caddyfile。
        """
        workflow = (DEPLOY.parent / '.github/workflows/ci.yml').read_text(encoding='utf-8')
        self.assertIn('caddy:2-alpine', workflow)
        self.assertIn('deploy/Caddyfile:/etc/caddy/Caddyfile:ro', workflow)
        self.assertIn(
            'validate --config /etc/caddy/Caddyfile --adapter caddyfile', workflow)

    def test_ci_installs_httpx2_for_starlette_testclient(self):
        """CI must install httpx2 so Starlette emits no httpx warning.
        CI 必须安装 httpx2，使 Starlette 不再发出 httpx 弃用警告。
        """
        workflow = (DEPLOY.parent / '.github/workflows/ci.yml').read_text(encoding='utf-8')
        self.assertIn('pytest httpx2', workflow)
        self.assertNotRegex(workflow, r'pytest httpx(?:\s|$)')

    def test_release_tree_includes_ble_and_validates_required_entry(self):
        """The OTA release tree must ship Master/BLE and fail before packing when absent.
        OTA 发布树必须包含 Master/BLE，缺失时在打包前直接失败。
        """
        workflow = (DEPLOY.parent / '.github/workflows/release.yml').read_text(encoding='utf-8')
        loop_line = next(
            (line for line in workflow.splitlines() if 'for d in ' in line), '')
        self.assertIn('BLE', loop_line, 'release.yml 的发布树复制循环缺少 BLE')
        self.assertIn('test -f release_tree/Master/BLE/requirements.txt', workflow)
        self.assertIn('missing required entry: Master/BLE/requirements.txt', workflow)

    def test_ci_cross_compiles_web_next_for_aarch64_musl(self):
        """ci-gate must keep the aarch64-unknown-linux-musl Web-Next build.
        ci-gate 必须保留 Web-Next 的 aarch64-unknown-linux-musl 交叉编译。
        """
        workflow = (DEPLOY.parent / '.github/workflows/ci.yml').read_text(encoding='utf-8')
        self.assertIn('Swatinem/rust-cache@v2', workflow)
        self.assertIn('workspaces: Master/Web-Next', workflow)
        self.assertIn('rustup target add aarch64-unknown-linux-musl', workflow)
        self.assertIn('cargo build --locked --release --target aarch64-unknown-linux-musl', workflow)
        self.assertIn('file target/aarch64-unknown-linux-musl/release/web_next', workflow)
        # Only PRs whose base is feat/feat/** (or a manual dispatch) perform the
        # cross build; dev/** pushes keep the shorter loop.
        # 仅以 feat/feat/** 为基分支的 PR（或手动触发）执行交叉编译；dev/** 推送保持短流程。
        self.assertIn("github.event_name == 'workflow_dispatch'", workflow)
        self.assertIn("github.base_ref == 'feat'", workflow)
        self.assertIn("startsWith(github.base_ref, 'feat/')", workflow)

    def test_ota_chassis_service_matches_iir_chassis_unit(self):
        """Verify Master/OTA settings and wp5.env.example align with iir-chassis.service.
        验证 Master/OTA 配置与 wp5.env.example 中的底盘服务名与 iir-chassis.service 一致。
        """
        settings = _load_settings('OTA')()
        self.assertEqual(settings.chassis_service, 'iir-chassis.service')
        self.assertEqual(settings.chassis_scope, 'user')
        self.assertEqual(settings.flash_cmd_device, '/dev/iir_chassis')
        self.assertEqual(settings.flash_device, '/dev/iir_chassis')
        self.assertTrue((DEPLOY / 'systemd/iir-chassis.service').is_file())

        env_text = (DEPLOY / 'wp5.env.example').read_text(encoding='utf-8')
        self.assertIn('IIR_OTA_CHASSIS_SERVICE=iir-chassis.service', env_text)
        self.assertIn('IIR_OTA_CHASSIS_SCOPE=user', env_text)
        self.assertIn('IIR_OTA_CHASSIS_DEVICE=/dev/iir_chassis', env_text)
        self.assertIn('STM32FLASH_DEVICE=/dev/iir_chassis', env_text)

    def test_gateway_and_ota_read_admin_tokens_with_the_same_precedence(self):
        env = {key: value for key, value in os.environ.items()
               if key not in ('IIR_ADMIN_TOKEN', 'IIR_OTA_ADMIN_TOKEN')}
        settings_types = [_load_settings('Gateway'), _load_settings('OTA')]
        cases = [
            ({}, ''),
            ({'IIR_ADMIN_TOKEN': '  current  '}, 'current'),
            ({'IIR_OTA_ADMIN_TOKEN': '  legacy  '}, 'legacy'),
            ({'IIR_ADMIN_TOKEN': '   ', 'IIR_OTA_ADMIN_TOKEN': '  legacy  '}, 'legacy'),
            ({'IIR_ADMIN_TOKEN': '  current  ', 'IIR_OTA_ADMIN_TOKEN': 'legacy'}, 'current'),
        ]
        for overrides, expected in cases:
            with self.subTest(overrides=overrides), patch.dict(os.environ, env | overrides, clear=True):
                self.assertEqual([settings.from_env().admin_token for settings in settings_types],
                                 [expected, expected])

    def test_gateway_settings_keep_path_resolution_and_empty_overrides(self):
        with patch.dict(os.environ, {'HOME': '/import-home', 'USERPROFILE': '/import-home'}, clear=True):
            settings_type = _load_settings('Gateway')

        env = {'HOME': '/runtime-home', 'USERPROFILE': '/runtime-home'}
        with patch.dict(os.environ, env, clear=True):
            defaults = settings_type()
            loaded = settings_type.from_env()
            self.assertEqual(defaults.media_dir, Path('/import-home/.cache/iir/captures'))
            self.assertEqual(loaded, settings_type(media_dir=Path('/runtime-home/.cache/iir/captures')))

            os.environ.update({
                'OPI_GATEWAY_MEDIA_DIR': '~/media',
                'OPI_GATEWAY_HISTORY_FILE': '  ~/history.jsonl  ',
                'OPI_GATEWAY_ALLOW_ORIGINS': ' https://one.example, ,https://two.example ',
                'OPI_GATEWAY_BACKEND': ' FAKE ',
                'OPI_GATEWAY_CAPTURE_TIMEOUT_S': '4.5',
                'OPI_GATEWAY_PORT': '9090',
                'OPI_GATEWAY_MAX_HISTORY': '20',
            })
            self.assertEqual(settings_type.from_env(), settings_type(
                backend='fake', media_dir=Path('/runtime-home/media'),
                history_file=Path('/runtime-home/history.jsonl'),
                allow_origins=('https://one.example', 'https://two.example'),
                capture_timeout_s=4.5, port=9090, max_history=20,
            ))

            os.environ.update({
                'OPI_GATEWAY_MEDIA_DIR': '', 'OPI_GATEWAY_HISTORY_FILE': ' ',
                'OPI_GATEWAY_ALLOW_ORIGINS': ' , ', 'OPI_GATEWAY_HOST': '',
            })
            loaded = settings_type.from_env()
            self.assertEqual(loaded.media_dir, Path('.'))
            self.assertEqual(loaded.history_file, Path('history.jsonl'))
            self.assertEqual(loaded.allow_origins, defaults.allow_origins)
            self.assertEqual(loaded.host, '')
            os.environ['OPI_GATEWAY_PORT'] = ''
            with self.assertRaises(ValueError):
                settings_type.from_env()

    def test_ota_settings_keep_path_resolution_and_empty_overrides(self):
        settings_type = _load_settings('OTA')
        env = {'HOME': '/runtime-home', 'USERPROFILE': '/runtime-home'}
        with patch.dict(os.environ, env, clear=True):
            defaults = settings_type()
            self.assertEqual(settings_type.from_env(), defaults)

            os.environ.update({
                'IIR_OTA_PACKAGE_DIR': '~/packages', 'IIR_OTA_WORK_DIR': '',
                'IIR_OTA_ROOT': '~/install', 'IIR_OTA_CHASSIS_DEVICE': ' /dev/chassis ',
                'STM32FLASH_DEVICE': ' ', 'STM32FLASH_INIT_SEQ': '',
                'IIR_OTA_CHASSIS_SERVICE': ' ', 'IIR_OTA_CHASSIS_SCOPE': 'INVALID',
                'IIR_OTA_HOST_RESTART_UNIT': ' ', 'IIR_OTA_HOST': '',
            })
            self.assertEqual(settings_type.from_env(), settings_type(
                host='', package_dir=Path('/runtime-home/packages'), work_dir=Path('.'),
                root=Path('~/install'), flash_cmd_device='/dev/chassis', flash_device='/dev/chassis',
                flash_init_seq='',
            ))
            os.environ['IIR_OTA_PORT'] = 'invalid'
            with self.assertRaises(ValueError):
                settings_type.from_env()

    def test_release_publishing_waits_for_a_host_test_gate(self):
        """release.yml must run the ci host suite before packing and publishing.
        release.yml 必须在打包发布前跑与 ci 相同的主机侧测试门禁。
        """
        workflow = (DEPLOY.parent / '.github/workflows/release.yml').read_text(encoding='utf-8')
        self.assertIn('  test-gate:', workflow)
        self.assertIn('needs: test-gate', workflow)
        self.assertLess(workflow.index('  test-gate:'), workflow.index('  build-release:'))
        self.assertIn('python3 scripts/check_architecture.py', workflow)
        self.assertIn('cmake --preset host-test', workflow)
        self.assertIn('cargo test --manifest-path Master/Web-Next/Cargo.toml', workflow)
        self.assertIn('python -m pytest Master/Gateway/tests', workflow)
        self.assertIn('python -m pytest Master/OTA/tests -q', workflow)
        self.assertIn('python -m pytest Master/BLE/tests -q', workflow)

    def test_ci_runs_the_android_unit_tests_inside_the_gate(self):
        """Android JVM tests and the APK build are required checks in ci-gate.
        Android 的 JVM 单测与 APK 构建必须是 ci-gate 内的必需检查。
        """
        workflow = (DEPLOY.parent / '.github/workflows/ci.yml').read_text(encoding='utf-8')
        jobs = yaml.safe_load(workflow)['jobs']
        self.assertIn('android-build-and-test', jobs)
        self.assertIn('android-build-and-test', jobs['ci-gate']['needs'])
        android_steps = jobs['android-build-and-test']['steps']
        self.assertTrue(any('gradle testDebugUnitTest' in (step.get('run') or '')
                            for step in android_steps))
        # The on-demand workflow must not duplicate the required check.
        # 按需工作流不得重复该必需检查。
        manual = (DEPLOY.parent / '.github/workflows/android-build.yml').read_text(encoding='utf-8')
        manual_on = yaml.safe_load(manual)[True]
        self.assertEqual(['workflow_dispatch'], sorted(manual_on))


if __name__ == '__main__':
    unittest.main()
