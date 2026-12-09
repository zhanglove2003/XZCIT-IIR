"""Unit tests for deploy/provision-robot.sh dry-run and non-interactive flows.

The tests always drive the real shell script as a subprocess inside a temporary
sandbox (bundle fixture, install root, state dir, config dir), so they are
hermetic and independent of the host filesystem layout (architecture rule R2).

deploy/provision-robot.sh 的 --dry-run / --non-interactive 路径单元测试。
全部通过子进程调用真实脚本，并在临时目录沙箱（bundle 夹具、安装根、状态目录、
配置目录）内运行，保证测试自洽且不依赖宿主机路径（架构规则 R2）。
"""

from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import stat
import subprocess
import tempfile
import textwrap
import unittest
from pathlib import Path

DEPLOY_DIR = Path(__file__).resolve().parents[1]
PROVISION = DEPLOY_DIR / "provision-robot.sh"
EXPORT_USB = DEPLOY_DIR / "export-usb-bundle.sh"
ENV_SCHEMA = DEPLOY_DIR / "ENV_SCHEMA.md"

STEP_ORDER = ("precheck", "hostname", "network", "secrets_tls",
              "peripherals_firmware", "install_health")
PRECHECK_ITEMS = ("bundle", "dialout", "disk", "usb_serial", "usb_lidar",
                  "usb_camera", "usb_audio")
TOKEN_KEYS = ("IIR_ADMIN_TOKEN", "IIR_INTERACTION_TOKEN",
              "IIR_MEDIA_AUTH_SECRET", "OPI_BRIDGE_TOKEN")
REQUIRED_ENV_KEYS = frozenset({
    "IIR_DEPLOY_DIR", "IIR_PYTHON", "IIR_MEDIAMTX_BIN", "IIR_CADDY_BIN",
    "IIR_KWS_KEYWORDS", "IIR_ROS_SETUP", "IIR_ROS_WS_SETUP", "IIR_OTA_ROOT",
    "IIR_ASR_SOURCE", "IIR_TLS_CERT", "IIR_TLS_KEY", "IIR_ADMIN_TOKEN",
    "IIR_INTERACTION_TOKEN", "IIR_MEDIA_AUTH_SECRET",
    "OPI_WEB_PASSWORD_SHA256", "OPI_BRIDGE_TOKEN",
    # Core-service variables added by C-WP5ENV@1.
    # C-WP5ENV@1 补全的核心服务变量。
    "IIR_WEB_BIN", "IIR_LAN_DOMAIN", "IIR_MEDIAMTX_CONFIG",
    "IIR_CAMERA_UPSTREAM", "IIR_WEB_BRIDGE", "IIR_RTSP_BASE",
    "IIR_MEDIAMTX_HTTP_BASE", "IIR_WEB_ORIGIN",
})
DEFAULT_CONFIG = {
    "hostname": "iir-robot-01",
    "admin_password": "Unit-Test-Pass-42",
    "asr_source": "alsa_input.usb-iir",
}
HEX64 = re.compile(r"^[0-9a-f]{64}$")
ENV_LINE = re.compile(r"^(?P<key>[A-Z][A-Z0-9_]*)=(?P<value>.*)$")


class _ProvisionRobotCaseBase(unittest.TestCase):
    """Shared sandbox fixtures; holds no test methods of its own.
    共享沙箱夹具；本身不包含测试方法，避免子类重复继承用例。
    """

    def setUp(self):
        self._case_seq = 0
        self._tmp = tempfile.TemporaryDirectory(prefix="provision-ut-")
        self.addCleanup(self._tmp.cleanup)
        self.tmp = Path(self._tmp.name)
        self.home = self.tmp / "home"
        self.home.mkdir()
        self.config_dir = self.tmp / "cfg"
        self.root = self.tmp / "root"
        self.root.mkdir()
        self.state_dir = self.tmp / "state"

    # --- fixtures -----------------------------------------------------------

    def _base_env(self, extra=None):
        # Strip inherited provisioning/OTA variables so each test starts clean.
        # 清理继承来的 provisioning/OTA 变量，保证每个用例从干净环境开始。
        env = {k: v for k, v in os.environ.items()
               if not k.startswith("IIR_PROVISION_")
               and k not in ("IIR_OTA_ROOT", "XDG_CONFIG_HOME", "BASH_ENV")}
        env["HOME"] = str(self.home)
        env.pop("IIR_ROS_SETUP", None)
        env.pop("IIR_ROS_WS_SETUP", None)
        env.pop("STM32FLASH_DEVICE", None)
        if extra:
            env.update({k: str(v) for k, v in extra.items()})
        return env

    def _run(self, *args, extra_env=None, timeout=120):
        return subprocess.run(
            ["bash", str(PROVISION), *[str(arg) for arg in args]],
            cwd=str(self.tmp), env=self._base_env(extra_env),
            capture_output=True, text=True, timeout=timeout, check=False)

    def _write_config(self, values=None, name="provision.conf", text=None):
        path = self.tmp / name
        if text is None:
            merged = dict(DEFAULT_CONFIG)
            merged.update(values or {})
            lines = ["# non-interactive answers"]
            lines.extend(f"{key}={value}" for key, value in merged.items())
            text = "\n".join(lines) + "\n"
        path.write_text(text, encoding="utf-8", newline="")
        return path

    def _manifest(self, version="1.2.3", with_venv=True):
        return {
            "schema_version": 1,
            "bundle_format": "iir-usb-bundle",
            "release_version": version,
            "created_at": "2026-01-01T00:00:00Z",
            "entries": {
                "release_tree": f"releases/{version}",
                "venv": "venv" if with_venv else "",
                "wheelhouse": "wheelhouse",
                "mediamtx_bin": "third_party/mediamtx/mediamtx",
                "caddy_bin": "third_party/caddy/caddy",
                "voice_models": "models",
                "firmware": "firmware/xzcit_iir_diff.bin",
            },
        }

    def _make_bundle(self, bundle_dir=None, manifest=None, version="1.2.3",
                     with_venv=True, with_install_scripts=False):
        bundle = Path(bundle_dir) if bundle_dir else self.tmp / "bundle"
        release = bundle / "releases" / version
        (release / "deploy").mkdir(parents=True, exist_ok=True)
        (release / "deploy" / "APP_MARKER.txt").write_text(
            "release marker\n", encoding="utf-8")
        if with_install_scripts:
            install_sh = release / "deploy" / "install.sh"
            install_sh.write_text(textwrap.dedent("""\
                #!/usr/bin/env bash
                set -euo pipefail
                printf 'fake-install IIR_DEPLOY_DIR=%s IIR_PYTHON=%s IIR_OTA_ROOT=%s\\n' \\
                    "${IIR_DEPLOY_DIR:-}" "${IIR_PYTHON:-}" "${IIR_OTA_ROOT:-}"
                """), encoding="utf-8")
            health_sh = release / "deploy" / "health.sh"
            health_sh.write_text(textwrap.dedent("""\
                #!/usr/bin/env bash
                set -euo pipefail
                printf 'fake-health IIR_DEPLOY_DIR=%s\\n' "${IIR_DEPLOY_DIR:-}"
                """), encoding="utf-8")
            for script in (install_sh, health_sh):
                script.chmod(0o755)

        if with_venv:
            venv_bin = bundle / "venv" / "bin"
            venv_bin.mkdir(parents=True, exist_ok=True)
            (venv_bin / "python").write_text(
                "#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
            (venv_bin / "python").chmod(0o755)

        for rel in ("third_party/mediamtx", "third_party/caddy"):
            (bundle / rel).mkdir(parents=True, exist_ok=True)
        for binary in ("third_party/mediamtx/mediamtx",
                       "third_party/caddy/caddy"):
            path = bundle / binary
            path.write_text("#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
            path.chmod(0o755)

        (bundle / "models" / "kws").mkdir(parents=True, exist_ok=True)
        (bundle / "models" / "kws" / "model.bin").write_bytes(b"model")
        (bundle / "firmware").mkdir(parents=True, exist_ok=True)
        (bundle / "firmware" / "xzcit_iir_diff.bin").write_bytes(b"firmware")

        doc = manifest if manifest is not None else self._manifest(
            version=version, with_venv=with_venv)
        self._write_manifest(bundle, doc)
        return bundle

    def _write_manifest(self, bundle, doc):
        (Path(bundle) / "manifest.json").write_text(
            json.dumps(doc, indent=2) + "\n", encoding="utf-8")

    def _dry_args(self, bundle, config):
        return ["--bundle-dir", str(bundle), "--dry-run", "--non-interactive",
                "--config", str(config), "--root", str(self.root),
                "--state-dir", str(self.state_dir),
                "--config-dir", str(self.config_dir)]

    def _assert_exit(self, result, expected):
        self.assertEqual(
            result.returncode, expected,
            msg=f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}")

    def _assert_no_writes(self):
        self.assertFalse((self.config_dir / "wp5.env").exists())
        self.assertFalse((self.root / "current").exists())
        self.assertFalse((self.root / "releases").exists())

    _SYSTEM_TOOLS = ("hostnamectl", "nmcli", "systemctl", "loginctl", "sudo",
                     "stm32flash")

    def _system_shims(self):
        """Stub out host-mutating tools so tests never touch the real system.

        Every stub records its argv into SHIM_LOG and exits 1, which drives the
        script's documented "warn and continue" paths deterministically.
        用无害桩替换会修改宿主机的工具；桩记录 argv 并返回 1，从而确定性地
        走脚本既有的“告警但不致命”分支，绝不触碰真实系统。
        """
        shim_dir = self.tmp / "shims"
        shim_dir.mkdir(exist_ok=True)
        for tool in self._SYSTEM_TOOLS:
            path = shim_dir / tool
            path.write_text(
                "#!/usr/bin/env bash\n"
                "printf '%s %s\\n' \"${0##*/}\" \"$*\" >> \"${SHIM_LOG:?}\"\n"
                "exit 1\n", encoding="utf-8")
            path.chmod(0o755)
        return {
            "PATH": f"{shim_dir}{os.pathsep}{os.environ.get('PATH', '')}",
            "SHIM_LOG": str(self.tmp / "shim.log"),
        }


    def _read_env_file(self, path):
        # Decode wp5.env and enforce the C-WP5ENV@1 encoding rules on the way.
        # 解析 wp5.env，同时按 C-WP5ENV@1 校验编码与换行规则。
        raw = path.read_bytes()
        self.assertFalse(raw.startswith(b"\xef\xbb\xbf"), "wp5.env has a BOM")
        self.assertNotIn(b"\r", raw, "wp5.env has CR/CRLF line endings")
        self.assertTrue(raw.endswith(b"\n"))
        text = raw.decode("utf-8")
        values = {}
        for line in text.splitlines():
            match = ENV_LINE.match(line)
            self.assertIsNotNone(match, f"non KEY=VALUE line: {line!r}")
            values[match.group("key")] = match.group("value")
        return values, text


class ProvisionRobotDryRunTest(_ProvisionRobotCaseBase):
    """Behaviour of the read-only dry-run mode.
    只读 dry-run 模式的行为。
    """

    # --- tests --------------------------------------------------------------

    def test_dry_run_prints_six_ordered_steps_and_prechecks(self):
        bundle = self._make_bundle()
        config = self._write_config()
        result = self._run(*self._dry_args(bundle, config))

        self._assert_exit(result, 0)
        for index, step in enumerate(STEP_ORDER, start=1):
            self.assertRegex(result.stdout,
                             rf"(?m)^plan: {index}/6 {re.escape(step)}")
        self.assertIn("steps: " + " ".join(STEP_ORDER), result.stdout)

        for item in PRECHECK_ITEMS:
            self.assertRegex(result.stdout, rf"(?m)^(PASS|WARN)\s+{item}\b")
        self.assertIn("PASS bundle", result.stdout)
        self.assertIn("valid (", result.stdout)
        self.assertIn("release 1.2.3", result.stdout)

        self.assertIn("wp5.env (redacted preview, not written)", result.stdout)
        # C-WP5ENV@1: the redacted preview still shows these non-sensitive keys.
        # C-WP5ENV@1：脱敏预览仍如实展示这些非敏感变量键。
        for line in (
            f"IIR_WEB_BIN={self.root}/current/Master/Web-Next/target/"
            "aarch64-unknown-linux-musl/release/web_next",
            "IIR_LAN_DOMAIN=iir-robot-01",
            f"IIR_MEDIAMTX_CONFIG={self.config_dir}/mediamtx.json",
            "IIR_CAMERA_UPSTREAM=",
            "IIR_WEB_BRIDGE=",
            "IIR_RTSP_BASE=rtsp://127.0.0.1:8554",
            "IIR_MEDIAMTX_HTTP_BASE=http://127.0.0.1:8889",
            "IIR_WEB_ORIGIN=https://iir-robot-01:8443",
        ):
            self.assertRegex(result.stdout, rf"(?m)^{re.escape(line)}$")
        self._assert_no_writes()

    def test_dry_run_redacts_tokens_and_plaintext_passwords(self):
        bundle = self._make_bundle()
        config = self._write_config({
            "hostname": "iir-robot-02",
            "admin_password": "Unit-Test-Pass-42",
            "wifi_ssid": "IIR-LAB",
            "wifi_password": "wifi-secret-99",
            "wifi_band": "5",
            "asr_source": "alsa_input.usb-iir",
        })
        result = self._run(*self._dry_args(bundle, config))

        self._assert_exit(result, 0)
        combined = result.stdout + result.stderr
        self.assertNotIn("Unit-Test-Pass-42", combined)
        self.assertNotIn("wifi-secret-99", combined)
        for key in TOKEN_KEYS:
            self.assertIn(f"{key}=<redacted>", result.stdout)
        self.assertNotRegex(result.stdout, r"IIR_(?:ADMIN|INTERACTION)_TOKEN=[0-9a-f]{16,}")
        self.assertIn("plan: 3/6 network -> wifi IIR-LAB (band 5)", result.stdout)
        # The dry-run preview never renders the plaintext admin password; with an
        # admin_password supplied the hash slot is the "<sha256-computed>" marker.
        # dry-run 预览绝不渲染管理员明文密码；提供了 admin_password 时哈希位为
        # "<sha256-computed>" 标记。
        self.assertIn("OPI_WEB_PASSWORD_SHA256=<sha256-computed>", result.stdout)
        self._assert_no_writes()

    def test_dry_run_without_non_interactive_tolerates_missing_values(self):
        bundle = self._make_bundle()
        result = self._run("--bundle-dir", str(bundle), "--dry-run",
                           "--root", str(self.root),
                           "--config-dir", str(self.config_dir))

        self._assert_exit(result, 0)
        self.assertIn("plan: 2/6 hostname -> <unset>", result.stdout)
        self.assertIn("IIR_ADMIN_TOKEN=<redacted>", result.stdout)
        # No admin_password supplied, so the hash slot stays "<unset>".
        # 未提供 admin_password 时哈希位仍为 "<unset>"。
        self.assertIn("OPI_WEB_PASSWORD_SHA256=<unset>", result.stdout)
        self._assert_no_writes()

    def test_dry_run_accepts_values_from_iir_provision_environment(self):
        bundle = self._make_bundle()
        env = {
            "IIR_PROVISION_HOSTNAME": "env-robot",
            "IIR_PROVISION_ADMIN_PASSWORD": "Env-Pass-77",
            "IIR_PROVISION_ASR_SOURCE": "alsa_input.usb-env",
        }
        result = self._run("--bundle-dir", str(bundle), "--dry-run",
                           "--non-interactive", "--root", str(self.root),
                           "--config-dir", str(self.config_dir),
                           extra_env=env)

        self._assert_exit(result, 0)
        self.assertIn("plan: 2/6 hostname -> env-robot", result.stdout)
        self.assertIn("IIR_ASR_SOURCE=alsa_input.usb-env", result.stdout)
        self.assertNotIn("Env-Pass-77", result.stdout + result.stderr)

    def test_dry_run_prints_wifi_and_static_network_plan(self):
        bundle = self._make_bundle()
        config = self._write_config({
            "wifi_ssid": "IIR-LAB",
            "wifi_password": "wifi-secret-99",
            "wifi_band": "5",
            "ip_mode": "static",
            "static_ip": "10.0.0.21/24",
            "gateway": "10.0.0.1",
            "dns": "10.0.0.53",
        })
        result = self._run(*self._dry_args(bundle, config))

        self._assert_exit(result, 0)
        self.assertIn("plan: 3/6 network -> wifi IIR-LAB (band 5) + ip_mode static",
                      result.stdout)
        self.assertIn(f"plan: 4/6 secrets_tls -> {self.config_dir}/wp5.env (0600)",
                      result.stdout)
        self.assertNotIn("wifi-secret-99", result.stdout + result.stderr)
        self.assertNotIn("10.0.0.21/24", result.stdout)
        self._assert_no_writes()

    def test_dry_run_honours_skip_flash_and_skip_systemd(self):
        bundle = self._make_bundle()
        config = self._write_config({"flash_firmware": "yes"})
        base = self._dry_args(bundle, config)

        skipped = self._run(*base, "--skip-flash", "--skip-systemd")
        self._assert_exit(skipped, 0)
        self.assertIn("plan: 5/6 peripherals_firmware -> udev rules, "
                      "flash_firmware=no", skipped.stdout)
        self.assertIn("plan: 6/6 install_health -> " + str(self.root) +
                      "/current (systemd skipped)", skipped.stdout)
        # Dry-run never executes the system-changing steps (only step 1 runs).
        # dry-run 不执行任何系统变更步骤（仅第 1 步预检实际运行）。
        self.assertNotIn("step 2/6 hostname", skipped.stdout)
        self.assertIn("step 1/6 precheck", skipped.stdout)

        default = self._run(*base)
        self._assert_exit(default, 0)
        self.assertIn("plan: 5/6 peripherals_firmware -> udev rules, "
                      "flash_firmware=yes", default.stdout)
        self.assertIn("plan: 6/6 install_health -> " + str(self.root) +
                      "/current + install.sh + health.sh", default.stdout)
        self._assert_no_writes()

    def test_dry_run_accepts_equals_form_arguments(self):
        bundle = self._make_bundle()
        config = self._write_config()
        result = self._run(
            f"--bundle-dir={bundle}", "--dry-run", "--non-interactive",
            f"--config={config}", f"--root={self.root}",
            f"--state-dir={self.state_dir}",
            f"--config-dir={self.config_dir}")

        self._assert_exit(result, 0)
        self.assertIn("steps: " + " ".join(STEP_ORDER), result.stdout)
        self._assert_no_writes()

    def test_dry_run_parses_comments_crlf_and_padded_keys(self):
        bundle = self._make_bundle()
        config = self._write_config(text=(
            "# comment line\r\n"
            "\r\n"
            "  hostname=iir-robot-03\r\n"
            "admin_password=Padded-Pass-5\r\n"
            "asr_source=alsa_input.usb-padded\r\n"))
        result = self._run(*self._dry_args(bundle, config))

        self._assert_exit(result, 0)
        self.assertIn("plan: 2/6 hostname -> iir-robot-03", result.stdout)
        self.assertIn("IIR_ASR_SOURCE=alsa_input.usb-padded", result.stdout)

    def test_bundle_layout_accepts_venv_or_wheelhouse_exclusively(self):
        venv_manifest = self._manifest(with_venv=True)
        venv_manifest["entries"]["wheelhouse"] = ""
        venv_bundle = self._make_bundle(
            bundle_dir=self.tmp / "bundle-venv", manifest=venv_manifest,
            with_venv=True)
        config = self._write_config()

        with self.subTest(case="venv-only"):
            result = self._run(*self._dry_args(venv_bundle, config))
            self._assert_exit(result, 0)

        wheel_manifest = self._manifest(with_venv=False)
        wheel_bundle = self._make_bundle(
            bundle_dir=self.tmp / "bundle-wheel", manifest=wheel_manifest,
            with_venv=False)
        (wheel_bundle / "wheelhouse").mkdir()
        with self.subTest(case="wheelhouse-fallback"):
            result = self._run(*self._dry_args(wheel_bundle, config))
            self._assert_exit(result, 0)

    def test_usb_export_round_trips_through_provisioner(self):
        source = self._make_bundle(bundle_dir=self.tmp / "export source")
        bundle = self.tmp / "USB bundle"
        config = self._write_config()
        firmware = source / "firmware/xzcit_iir_diff.bin"
        # An exporter input can contain both runtimes. Prefer the venv first,
        # then re-export with wheels only to exercise replacement of the venv.
        (source / "wheelhouse").mkdir()
        (source / "wheelhouse/example.whl").write_bytes(b"wheel")
        command = ["bash", str(EXPORT_USB), "--usb-dir", str(bundle),
                   "--source-root", str(source), "--firmware", str(firmware)]
        env = {key: value for key, value in self._base_env().items()
               if not key.startswith("IIR_BUNDLE_")}
        env["IIR_RELEASE_VERSION"] = "1.2.3"

        for active, absent in (("venv", "wheelhouse"), ("wheelhouse", "venv")):
            with self.subTest(runtime=active):
                if active == "wheelhouse":
                    shutil.rmtree(source / "venv")
                plan = subprocess.run([*command, "--dry-run"], env=env,
                                      capture_output=True, text=True, timeout=120)
                self._assert_exit(plan, 0)
                if active == "venv":
                    self.assertFalse(bundle.exists())
                export = subprocess.run(command, env=env, capture_output=True, text=True, timeout=120)
                self._assert_exit(export, 0)
                actual = json.loads((bundle / "manifest.json").read_text(encoding="utf-8"))
                expected = self._manifest(with_venv=active == "venv")
                del expected["entries"][absent]
                self.assertRegex(actual.pop("created_at"), r"^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ$")
                del expected["created_at"]
                self.assertEqual(actual, expected)
                self.assertIn(f"{bundle}/{active}", plan.stdout)
                self.assertFalse((bundle / absent).exists())
                self._assert_exit(self._run(*self._dry_args(bundle, config)), 0)
                self._assert_no_writes()

    def test_help_exits_zero_and_documents_the_cli(self):
        for flag in ("--help", "-h"):
            with self.subTest(flag=flag):
                result = self._run(flag)
                self._assert_exit(result, 0)
                for option in ("--bundle-dir", "--non-interactive", "--dry-run",
                               "--config", "--root", "--state-dir",
                               "--config-dir", "--skip-systemd",
                               "--skip-flash", "--help"):
                    self.assertIn(option, result.stdout)
                self.assertIn("Exit codes: 0 success; 1 bundle/manifest missing "
                              "or invalid (any mode);", result.stdout)


class ProvisionRobotFailureTest(_ProvisionRobotCaseBase):
    """Exit-code contracts for invalid bundles and invalid configuration.
    非法 bundle 与非法配置的退出码契约。
    """

    def test_missing_or_invalid_bundle_exits_one(self):
        valid_config = self._write_config()

        def _broken_manifest(name, mutator, message):
            bundle = self._make_bundle(bundle_dir=self.tmp / name)
            doc = self._manifest()
            mutator(doc)
            self._write_manifest(bundle, doc)
            return name, bundle, message

        cases = []

        empty_dir = self.tmp / "empty-bundle"
        empty_dir.mkdir()
        cases.append(("missing-manifest", empty_dir, "bundle manifest missing"))

        bad_json = self.tmp / "bad-json"
        bad_json.mkdir()
        (bad_json / "manifest.json").write_text("{not json", encoding="utf-8")
        cases.append(("invalid-json", bad_json, "unreadable manifest"))

        array_root = self._make_bundle(bundle_dir=self.tmp / "array-root")
        self._write_manifest(array_root, [])
        cases.append(("array-root", array_root, "manifest root must be an object"))

        cases.append(("missing-directory", self.tmp / "no-such-bundle",
                      "bundle directory is not accessible"))
        cases.extend([
            _broken_manifest("schema-version", lambda d: d.update(schema_version=2),
                             "manifest schema_version/bundle_format mismatch"),
            _broken_manifest("bundle-format", lambda d: d.update(bundle_format="zip"),
                             "manifest schema_version/bundle_format mismatch"),
            _broken_manifest("release-version", lambda d: d.pop("release_version"),
                             "manifest release_version missing"),
            _broken_manifest("array-entries", lambda d: d.update(entries=["release_tree"]),
                             "manifest entries must be an object"),
            _broken_manifest("null-entries", lambda d: d.update(entries=None),
                             "manifest entries must be an object"),
            _broken_manifest("omitted-entries", lambda d: d.pop("entries"),
                             "manifest entries.release_tree missing"),
            _broken_manifest("missing-entry", lambda d: d["entries"].pop("release_tree"),
                             "manifest entries.release_tree missing"),
            _broken_manifest("absolute-entry", lambda d: d["entries"].update(mediamtx_bin="/usr/bin/mediamtx"),
                             "manifest entry path escapes the bundle root"),
            _broken_manifest("dotdot-entry", lambda d: d["entries"].update(caddy_bin="../escape/caddy"),
                             "manifest entry path escapes the bundle root"),
            _broken_manifest("pipe-character", lambda d: d.update(release_version="1.2.3|oops"),
                             "manifest entry contains an unsupported '|' character"),
        ])
        no_runtime = self._make_bundle(bundle_dir=self.tmp / "bundle-no-runtime", with_venv=False)
        cases.append(("no-runtime", no_runtime, "bundle provides neither a venv directory nor a wheelhouse"))

        missing_payload = self._make_bundle(bundle_dir=self.tmp / "bundle-payload")
        shutil.rmtree(missing_payload / "models")
        cases.append(("missing-payload", missing_payload, "bundle entry missing: models"))

        for name, bundle, message in cases:
            with self.subTest(case=name):
                result = self._run(*self._dry_args(bundle, valid_config))
                self._assert_exit(result, 1)
                self.assertIn("ERROR:", result.stderr)
                self.assertIn(message, result.stderr)
                self.assertNotIn("Traceback", result.stderr)
                self.assertNotIn("plan:", result.stdout)
                self._assert_no_writes()

        with self.subTest(case="no-bundle-argument"):
            result = self._run("--dry-run", "--non-interactive",
                               "--config", str(valid_config),
                               "--config-dir", str(self.config_dir))
            self._assert_exit(result, 1)
            self.assertIn("no bundle directory given", result.stderr)

    def test_invalid_configuration_exits_two(self):
        bundle = self._make_bundle()
        base = ["--bundle-dir", str(bundle), "--dry-run", "--non-interactive",
                "--root", str(self.root), "--config-dir", str(self.config_dir)]

        def _config(**values):
            # Each case gets its own file: the cases list is built eagerly, so a
            # shared filename would leave the last config on disk for every case.
            # 每个用例独占配置文件：cases 列表会被一次性构建，复用同一文件名
            # 会导致所有用例最终读取最后一份配置。
            self._case_seq += 1
            return str(self._write_config(
                values, name=f"case-{self._case_seq}.conf"))

        cases = [
            ("missing-file", ["--config", str(self.tmp / "absent.conf")],
             "config file not found"),
            ("missing-hostname", ["--config", _config(hostname="",
                                                     admin_password="Pass-123")],
             "missing required config value: hostname"),
            ("missing-admin-password", ["--config", _config(admin_password="")],
             "missing required config value: admin_password"),
            ("static-without-ip", ["--config", _config(ip_mode="static",
                                                       static_ip="")],
             "missing required config value: static_ip"),
            ("wifi-band", ["--config", _config(wifi_band="6")],
             "wifi_band must be one of"),
            ("ip-mode", ["--config", _config(ip_mode="bridge")],
             "ip_mode must be one of"),
            ("flash-firmware", ["--config", _config(flash_firmware="maybe")],
             "flash_firmware must be one of"),
            ("unknown-key", ["--config", _config(camera="/dev/video9")],
             "unsupported config key: camera"),
            ("malformed-line", ["--config", str(self._write_config(
                name="malformed.conf", text="hostname\n"))],
             "is not key=value"),
            ("empty-key", ["--config", str(self._write_config(
                name="empty-key.conf", text="=value\n"))],
             "has an empty key"),
            ("unknown-argument", ["--bogus"], "unknown argument: --bogus"),
            ("dangling-bundle-option", ["--bundle-dir"],
             "--bundle-dir requires a value"),
            ("empty-root", ["--root", ""], "--root must not be empty"),
        ]

        for name, extra, message in cases:
            with self.subTest(case=name):
                result = self._run(*base, *extra)
                self._assert_exit(result, 2)
                self.assertIn(message, result.stderr)
                self.assertNotIn("plan:", result.stdout)
                self._assert_no_writes()

        with self.subTest(case="missing-required-bundle-while-config-invalid"):
            result = self._run("--dry-run", "--non-interactive", "--bogus")
            self._assert_exit(result, 2)


class ProvisionRobotNonInteractiveTest(_ProvisionRobotCaseBase):
    """End-to-end non-interactive installation into a sandboxed root.
    在沙箱安装根内执行非交互式完整安装。
    """

    def _non_interactive_args(self, bundle, config, *extra):
        return ["--bundle-dir", str(bundle), "--non-interactive",
                "--config", str(config), "--root", str(self.root),
                "--state-dir", str(self.state_dir),
                "--config-dir", str(self.config_dir), *extra]

    def test_non_interactive_run_writes_contract_compliant_wp5_env(self):
        bundle = self._make_bundle(with_install_scripts=True)
        config = self._write_config({
            "hostname": "iir-robot-01",
            "admin_password": "Unit-Test-Pass-42",
            "asr_source": "alsa_input.usb-iir",
        })
        result = self._run(*self._non_interactive_args(
            bundle, config, "--skip-flash"),
            extra_env=self._system_shims())

        self._assert_exit(result, 0)
        self.assertIn("hostnamectl failed; set the hostname manually",
                      result.stderr)
        self.assertIn("step 1/6 precheck", result.stdout)
        self.assertIn("step 6/6 install_health", result.stdout)
        self.assertIn("fake-install IIR_DEPLOY_DIR=" +
                      f"{self.root}/current/deploy", result.stdout)
        self.assertIn("fake-health IIR_DEPLOY_DIR=" +
                      f"{self.root}/current/deploy", result.stdout)
        self.assertIn("installation and health check completed", result.stdout)

        target = self.config_dir / "wp5.env"
        self.assertTrue(target.is_file())
        self.assertEqual(stat.S_IMODE(target.stat().st_mode), 0o600)
        self.assertFalse((self.config_dir / "wp5.env.tmp").exists())

        values, text = self._read_env_file(target)
        self.assertTrue(REQUIRED_ENV_KEYS.issubset(values.keys()),
                        f"missing keys: {REQUIRED_ENV_KEYS - set(values)}")
        schema = ENV_SCHEMA.read_text(encoding="utf-8")
        for key in values:
            self.assertIn(f"`{key}`", schema,
                          f"{key} is not registered in deploy/ENV_SCHEMA.md")

        self.assertEqual(values["IIR_DEPLOY_DIR"],
                         f"{self.root}/current/deploy")
        self.assertEqual(values["IIR_PYTHON"],
                         f"{self.root}/current/venv/bin/python")
        self.assertEqual(values["IIR_OTA_ROOT"], str(self.root))
        self.assertEqual(values["IIR_ASR_SOURCE"], "alsa_input.usb-iir")
        # C-WP5ENV@1: core-service variables and their defaults.
        # C-WP5ENV@1：核心服务变量及其默认值。
        self.assertEqual(
            values["IIR_WEB_BIN"],
            f"{self.root}/current/Master/Web-Next/target/"
            "aarch64-unknown-linux-musl/release/web_next")
        self.assertEqual(values["IIR_LAN_DOMAIN"], "iir-robot-01")
        self.assertEqual(values["IIR_MEDIAMTX_CONFIG"],
                         f"{self.config_dir}/mediamtx.json")
        self.assertEqual(values["IIR_CAMERA_UPSTREAM"], "")
        self.assertEqual(values["IIR_WEB_BRIDGE"], "")
        self.assertEqual(values["IIR_RTSP_BASE"], "rtsp://127.0.0.1:8554")
        self.assertEqual(values["IIR_MEDIAMTX_HTTP_BASE"],
                         "http://127.0.0.1:8889")
        self.assertEqual(values["IIR_WEB_ORIGIN"],
                         "https://iir-robot-01:8443")
        expected_hash = hashlib.sha256(b"Unit-Test-Pass-42").hexdigest()
        self.assertEqual(values["OPI_WEB_PASSWORD_SHA256"], expected_hash)
        for key in TOKEN_KEYS:
            self.assertRegex(values[key], HEX64)
        self.assertEqual(len({values[key] for key in TOKEN_KEYS}), len(TOKEN_KEYS))

        self.assertNotIn("Unit-Test-Pass-42", text)
        self.assertNotIn("Unit-Test-Pass-42", result.stdout + result.stderr)

        # TLS material is generated when openssl is available.
        # 宿主机存在 openssl 时，TLS 证书与私钥必须生成且私钥为 0600。
        if shutil.which("openssl"):
            self.assertEqual(values["IIR_TLS_CERT"],
                             f"{self.config_dir}/tls/iir.crt")
            self.assertEqual(values["IIR_TLS_KEY"],
                             f"{self.config_dir}/tls/iir.key")
            self.assertTrue(Path(values["IIR_TLS_CERT"]).is_file())
            key_path = Path(values["IIR_TLS_KEY"])
            self.assertTrue(key_path.is_file())
            self.assertEqual(stat.S_IMODE(key_path.stat().st_mode), 0o600)

            # C-CERT-SAN@1: the certificate must cover the hostname, its mDNS
            # name and the current primary IP.
            # C-CERT-SAN@1：证书须覆盖主机名、mDNS 名与当前主 IP。
            cert_text = subprocess.run(
                ["openssl", "x509", "-in", values["IIR_TLS_CERT"],
                 "-noout", "-text"],
                capture_output=True, text=True, check=True).stdout
            self.assertIn("DNS:iir-robot-01", cert_text)
            self.assertIn("DNS:iir-robot-01.local", cert_text)
            primary_ip = subprocess.run(
                ["hostname", "-I"], capture_output=True, text=True).stdout.split()
            if primary_ip:
                self.assertIn(f"IP Address:{primary_ip[0]}", cert_text)

        self.assertEqual(os.readlink(self.root / "current"), "releases/1.2.3")
        self.assertEqual(os.readlink(self.root / "models" / "current"), "1.2.3")
        release = self.root / "releases" / "1.2.3"
        self.assertTrue((release / "deploy" / "APP_MARKER.txt").is_file())
        self.assertTrue((release / "venv" / "bin" / "python").is_file())
        for binary in ("third_party/mediamtx/mediamtx",
                       "third_party/caddy/caddy"):
            installed = release / binary
            self.assertTrue(installed.is_file())
            self.assertTrue(installed.stat().st_mode & stat.S_IXUSR)
        self.assertTrue((release / "deploy" / "install.sh").is_file())
        self.assertTrue(self.state_dir.is_dir())

    def test_existing_wp5_env_is_backed_up_atomically(self):
        bundle = self._make_bundle()
        config = self._write_config()
        self.config_dir.mkdir(parents=True)
        target = self.config_dir / "wp5.env"
        target.write_text("OLD_KEY=old-value\n", encoding="utf-8")

        result = self._run(*self._non_interactive_args(
            bundle, config, "--skip-flash", "--skip-systemd"),
            extra_env=self._system_shims())

        self._assert_exit(result, 0)
        self.assertIn("systemd installation skipped", result.stderr)
        backups = sorted(self.config_dir.glob("wp5.env.bak.*"))
        self.assertEqual(len(backups), 1, f"backups: {backups}")
        self.assertIn("OLD_KEY=old-value", backups[0].read_text(encoding="utf-8"))
        values, text = self._read_env_file(target)
        self.assertEqual(stat.S_IMODE(target.stat().st_mode), 0o600)
        self.assertNotIn("OLD_KEY", text)
        self.assertIn("IIR_ADMIN_TOKEN", values)
        self.assertFalse((self.config_dir / "wp5.env.tmp").exists())

    def test_non_interactive_wifi_and_static_paths_stay_non_fatal(self):
        bundle = self._make_bundle()
        config = self._write_config({
            "wifi_ssid": "IIR-LAB",
            "wifi_password": "wifi-secret-99",
            "wifi_band": "2.4",
            "ip_mode": "static",
            "static_ip": "10.0.0.21/24",
            "gateway": "10.0.0.1",
            "dns": "10.0.0.53",
        })
        env = self._system_shims()
        result = self._run(*self._non_interactive_args(
            bundle, config, "--skip-flash", "--skip-systemd"), extra_env=env)

        self._assert_exit(result, 0)
        self.assertIn("wifi target: ssid=IIR-LAB band=2.4 password=<redacted>",
                      result.stdout)
        self.assertIn("static ip: 10.0.0.21/24 gateway=10.0.0.1 dns=10.0.0.53",
                      result.stdout)
        self.assertIn("wifi connection to IIR-LAB failed", result.stderr)
        self.assertIn("no active NetworkManager connection for the static address",
                      result.stderr)
        self.assertNotIn("wifi-secret-99", result.stdout + result.stderr)

        # The password must travel through argv only, never through logging.
        # 密码只允许经 argv 传递给 nmcli，不允许出现在日志/输出中。
        shim_log = Path(env["SHIM_LOG"]).read_text(encoding="utf-8")
        self.assertIn("nmcli --wait 30 device wifi connect IIR-LAB "
                      "password wifi-secret-99 band bg", shim_log)
        self.assertIn("nmcli -t -f NAME,TYPE connection show --active", shim_log)
        self.assertIn("hostnamectl set-hostname iir-robot-01", shim_log)

    def test_install_health_degrades_when_peripherals_missing(self):
        bundle = self._make_bundle(with_install_scripts=True)
        # Force the health gate to fail so the degradation branch is exercised.
        # 强制健康门控失败，以验证外设缺失时的降级分支。
        failing_health = bundle / "releases" / "1.2.3" / "deploy" / "health.sh"
        failing_health.write_text(
            "#!/usr/bin/env bash\nexit 1\n", encoding="utf-8")
        failing_health.chmod(0o755)
        if Path("/dev/iir_lidar").exists():
            self.skipTest("/dev/iir_lidar present; cannot force lidar miss")

        # Shim lsusb to report no adapter so the lidar probe misses deterministically
        # even on hosts with a real USB-UART adapter attached.
        # 用桩让 lsusb 不报告适配器，保证 lidar 探测在装有真实 USB-UART 的宿主机上也确定性失败。
        shim_dir = self.tmp / "lsusb-shim"
        shim_dir.mkdir()
        lsusb = shim_dir / "lsusb"
        lsusb.write_text("#!/usr/bin/env bash\nexit 1\n", encoding="utf-8")
        lsusb.chmod(0o755)

        config = self._write_config()
        env = self._system_shims()
        env["PATH"] = f"{shim_dir}{os.pathsep}{env['PATH']}"

        result = self._run(*self._non_interactive_args(
            bundle, config, "--skip-flash"), extra_env=env)

        self._assert_exit(result, 0)
        self.assertIn("WARN usb_lidar", result.stdout)
        self.assertIn("peripherals not attached; skipping full health gate",
                      result.stderr)
        self.assertIn("run deploy/health.sh after wiring", result.stderr)

    def test_wheelhouse_fallback_builds_venv_with_pip_no_index(self):
        wheel_manifest = self._manifest(with_venv=False)
        bundle = self._make_bundle(
            bundle_dir=self.tmp / "bundle-wheel", manifest=wheel_manifest,
            with_venv=False)
        (bundle / "wheelhouse").mkdir()
        (bundle / "wheelhouse" / "dummy-1.0-py3-none-any.whl").write_bytes(b"")
        config = self._write_config()

        # Fake python3 only intercepts `-m venv`; a fake pip records its args.
        # Use a shim so the test stays hermetic on hosts without python3-venv.
        # 伪 python3 仅拦截 `-m venv`，伪 pip 记录参数；使测试在缺少
        # python3-venv 的宿主机上仍可自证 wheelhouse 回退契约。
        real_python = shutil.which("python3")
        if real_python is None:
            self.skipTest("python3 is unavailable on this host")
        shim_dir = self.tmp / "shim"
        shim_dir.mkdir()
        pip_log = self.tmp / "pip-args.log"
        python_shim = shim_dir / "python3"
        python_shim.write_text(
            "#!/usr/bin/env bash\n"
            "if [ \"${1-}\" = \"-m\" ] && [ \"${2-}\" = \"venv\" ]; then\n"
            "  target=${3:?venv target}\n"
            "  mkdir -p \"$target/bin\"\n"
            "  printf '#!/usr/bin/env bash\\nprintf \"%%s\\\\n\" \"$*\" >> "
            "\"${PIP_ARGS_LOG:?}\"\\n' > \"$target/bin/pip\"\n"
            "  printf '#!/usr/bin/env bash\\nexit 0\\n' > \"$target/bin/python\"\n"
            "  chmod 0755 \"$target/bin/pip\" \"$target/bin/python\"\n"
            "  exit 0\n"
            "fi\n"
            f"exec \"{real_python}\" \"$@\"\n", encoding="utf-8")
        python_shim.chmod(0o755)
        env = self._system_shims()
        env["PATH"] = f"{shim_dir}{os.pathsep}{env['PATH']}"
        env["PIP_ARGS_LOG"] = str(pip_log)

        result = self._run(*self._non_interactive_args(
            bundle, config, "--skip-flash", "--skip-systemd"), extra_env=env)

        self._assert_exit(result, 0)
        release = self.root / "releases" / "1.2.3"
        self.assertTrue((release / "venv" / "bin" / "python").is_file())
        pip_args = pip_log.read_text(encoding="utf-8")
        self.assertIn("install --no-index --find-links", pip_args)
        self.assertIn("wheelhouse", pip_args)
        self.assertIn("dummy-1.0-py3-none-any.whl", pip_args)
        self.assertEqual(os.readlink(self.root / "current"), "releases/1.2.3")


class ProvisionRobotInteractiveTest(_ProvisionRobotCaseBase):
    """Interactive whiptail flow, driven by a scripted whiptail stub.

    The stub never touches a terminal; it answers by matching the dialog title
    and records every invocation, so the interactive branch is covered without
    a TTY and without changing the host.
    交互式 whiptail 流程由脚本化桩驱动：桩按对话框标题作答并记录调用，
    无需真实 TTY，也不修改宿主机。
    """

    def _whiptail_stub(self):
        shim_dir = self.tmp / "whiptail-shim"
        shim_dir.mkdir()
        log = self.tmp / "whiptail.log"
        stub = shim_dir / "whiptail"
        stub.write_text(textwrap.dedent("""\
            #!/usr/bin/env bash
            printf '%s\\n' "$*" >> "${WHIPTAIL_LOG:?}"
            case "$*" in
                *"Robot hostname:"*) printf 'iir-robot-ix' >&2; exit 0 ;;
                *"ASR audio source:"*) printf 'alsa_input.usb-interactive' >&2; exit 0 ;;
                *"--passwordbox"*) printf 'Interactive-Pass-9' >&2; exit 0 ;;
                *"IPv4 mode:"*) printf 'dhcp' >&2; exit 0 ;;
                *"Configure a Wi-Fi network?"*) exit 1 ;;
                *"Flash the STM32 firmware now?"*) exit 1 ;;
                *"--yesno"*) exit 0 ;;
            esac
            exit 0
            """), encoding="utf-8")
        stub.chmod(0o755)
        env = self._system_shims()
        env["PATH"] = f"{shim_dir}{os.pathsep}{env['PATH']}"
        env["WHIPTAIL_LOG"] = str(log)
        return env, log


    def test_interactive_run_answers_all_steps(self):
        bundle = self._make_bundle(with_install_scripts=True)
        env, whiptail_log = self._whiptail_stub()
        env["IIR_PROVISION_HOSTNAME"] = "iir-robot-ix"
        env["IIR_PROVISION_ADMIN_PASSWORD"] = "Interactive-Pass-9"
        result = self._run("--bundle-dir", str(bundle),
                           "--root", str(self.root),
                           "--state-dir", str(self.state_dir),
                           "--config-dir", str(self.config_dir),
                           "--skip-flash", extra_env=env)

        self._assert_exit(result, 0)
        self.assertNotIn("plan:", result.stdout)
        self.assertIn("step 2/6 hostname -> iir-robot-ix", result.stdout)
        self.assertIn("step 4/6 secrets_tls", result.stdout)
        self.assertIn("step 6/6 install_health", result.stdout)
        self.assertIn("installation and health check completed", result.stdout)

        dialogs = whiptail_log.read_text(encoding="utf-8")
        for prompt in ("Step 1/6 precheck", "ASR audio source:",
                       "IPv4 mode:", "Install release"):
            self.assertIn(prompt, dialogs)
        self.assertNotIn("Wi-Fi SSID:", dialogs)

        values, text = self._read_env_file(self.config_dir / "wp5.env")
        self.assertEqual(values["IIR_ASR_SOURCE"], "alsa_input.usb-interactive")
        self.assertNotIn("Interactive-Pass-9", text)
        self.assertNotIn("Interactive-Pass-9", result.stdout + result.stderr)
        self.assertEqual(
            stat.S_IMODE((self.config_dir / "wp5.env").stat().st_mode), 0o600)


class CaddyfileHostCompatibilityTest(unittest.TestCase):
    """C-CADDY-HOST@1: the 8443 site listens on every host.
    C-CADDY-HOST@1：8443 站点监听所有主机，兼容 IP/域名/.local。
    """

    def test_https_site_is_not_bound_to_lan_domain(self):
        caddy = (DEPLOY_DIR / "Caddyfile").read_text(encoding="utf-8")
        self.assertIn(":{$IIR_WEB_PORT:8443} {", caddy)
        self.assertNotIn("{$IIR_LAN_DOMAIN}:{$IIR_WEB_PORT:8443} {", caddy)

    def test_plain_http_redirect_entry_is_unchanged(self):
        caddy = (DEPLOY_DIR / "Caddyfile").read_text(encoding="utf-8")
        self.assertIn("http://:8080 {", caddy)
        self.assertIn("tls {$IIR_TLS_CERT} {$IIR_TLS_KEY}", caddy)


if __name__ == "__main__":
    unittest.main()
