"""Unit tests for deploy/bootstrap-github.sh.

The tests drive the real shell script as a subprocess inside a temporary
sandbox. A stub ``curl`` redirects every download to local fixture files and
mocks the iir-ota-agent endpoints, so no real network is touched.

deploy/bootstrap-github.sh 的单元测试：以子进程驱动真实脚本，在临时沙箱内用桩
curl 把下载重定向到本地夹具文件并模拟 iir-ota-agent 接口，全程不访问真实网络。
"""

from __future__ import annotations

import io
import json
import os
import shutil
import subprocess
import tarfile
import tempfile
import textwrap
import unittest
from pathlib import Path

DEPLOY_DIR = Path(__file__).resolve().parents[1]
BOOTSTRAP = DEPLOY_DIR / "bootstrap-github.sh"

VERSION = "1.2.3"
TAG = f"v{VERSION}"
OTA_NAME = f"xzcit-iir-ota-{VERSION}.tar.gz"
ASSETS_NAME = "xzcit-iir-assets-v1.tar.gz"
ASSETS_TAG = "assets-v1"
FIRMWARE_NAME = "xzcit_iir_diff.bin"
REPO = "zhanglove2003/dev-xzcit-iir"
DEFAULT_BASE = f"https://github.com/{REPO}/releases/download"

FAKE_PROVISION = textwrap.dedent("""\
    #!/usr/bin/env bash
    set -euo pipefail
    : "${IIR_TEST_PROVISION_MARKER:?marker not set}"
    printf '%s\\n' "$@" > "$IIR_TEST_PROVISION_MARKER"
    printf 'fake-provision-ok\\n'
""")

STUB_CURL = textwrap.dedent("""\
    #!/usr/bin/env bash
    set -euo pipefail
    out=""
    method="GET"
    url=""
    proxy_args=()
    while [ $# -gt 0 ]; do
        case "$1" in
            -o) out=$2; shift 2 ;;
            -X) method=$2; shift 2 ;;
            -x) proxy_args+=("$2"); shift 2 ;;
            -F|-H|-d|--retry) shift 2 ;;
            -fSL|-fsS|-fsSL|-C|-sS|-L) shift ;;
            -*) shift ;;
            *) url=$1; shift ;;
        esac
    done
    if [ -n "${STUB_LOG:-}" ]; then
        {
            printf '%s %s' "$method" "$url"
            for proxy in "${proxy_args[@]}"; do
                printf '\\t%s' "$proxy"
            done
            printf '\\n'
        } >> "$STUB_LOG"
    fi
    case "$url" in
        *api/ota/status) exit 0 ;;
        *api/ota/upload) printf '{"package_id":"pkg-test-1"}'; exit 0 ;;
        *api/ota/apply) printf '{"ok":true}'; exit 0 ;;
    esac
    base=${url%%\\?*}
    base=${base##*/}
    src="${STUB_SRC:?}/$base"
    if [ ! -f "$src" ]; then
        echo "stub-curl: missing fixture $base" >&2
        exit 22
    fi
    if [ -n "$out" ]; then
        cp -f "$src" "$out"
    else
        cat "$src"
    fi
""")


def _sha256(data: bytes) -> str:
    import hashlib
    return hashlib.sha256(data).hexdigest()


def _add_bytes(tar: tarfile.TarFile, name: str, data: bytes, mode: int = 0o644) -> None:
    info = tarfile.TarInfo(name)
    info.size = len(data)
    info.mode = mode
    tar.addfile(info, io.BytesIO(data))


class BootstrapGithubTestCase(unittest.TestCase):
    """Shared sandbox fixtures and helpers.
    共享沙箱夹具与辅助方法。
    """

    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory(prefix="bootstrap-ut-")
        self.addCleanup(self._tmp.cleanup)
        self.tmp = Path(self._tmp.name)

        self.root = self.tmp / "root"
        self.root.mkdir()
        self.bundle = self.tmp / "bundle"
        self.work = self.tmp / "work"
        self.home = self.tmp / "home"
        self.home.mkdir()
        self.cfg = self.tmp / "cfg"
        self.cfg.mkdir()

        self.stub_src = self.tmp / "fixtures"
        self.stub_src.mkdir()
        self.stub_bin = self.tmp / "bin"
        self.stub_bin.mkdir()
        self.stub_log = self.tmp / "curl.log"
        self.provision_marker = self.tmp / "provision.marker"

        curl = self.stub_bin / "curl"
        curl.write_text(STUB_CURL, encoding="utf-8")
        curl.chmod(0o755)

        (self.stub_src / "ros.key").write_bytes(b"fake-ros-key\n")

        self.ota_sha, self.fw_sha = self._make_ota()
        self.assets_sha = self._make_assets()
        self._write_sums()
        self._write_assets_sha()

    # --- fixture builders ---------------------------------------------------

    def _make_ota(self) -> tuple[str, str]:
        inner = io.BytesIO()
        with tarfile.open(fileobj=inner, mode="w:gz") as tar:
            _add_bytes(tar, "deploy/provision-robot.sh", FAKE_PROVISION.encode(), 0o755)
            _add_bytes(tar, "deploy/health.sh", b"#!/usr/bin/env bash\nexit 0\n", 0o755)
            _add_bytes(tar, "Master/iir_common/__init__.py", b"", 0o644)
        ota = io.BytesIO()
        with tarfile.open(fileobj=ota, mode="w:gz") as tar:
            _add_bytes(tar, "master/xzcit_iir_master.tar.gz", inner.getvalue())
            _add_bytes(tar, "firmware/xzcit_iir_diff.bin", b"firmware-bytes")
            _add_bytes(tar, "manifest.json", b'{"schema_version":1}\n')
        ota_bytes = ota.getvalue()
        (self.stub_src / OTA_NAME).write_bytes(ota_bytes)
        (self.stub_src / FIRMWARE_NAME).write_bytes(b"firmware-bytes")
        return _sha256(ota_bytes), _sha256(b"firmware-bytes")

    def _make_assets(self) -> str:
        buf = io.BytesIO()
        with tarfile.open(fileobj=buf, mode="w:gz") as tar:
            _add_bytes(tar, "third_party/mediamtx/mediamtx", b"#!/bin/sh\nexit 0\n", 0o755)
            _add_bytes(tar, "third_party/caddy/caddy", b"#!/bin/sh\nexit 0\n", 0o755)
            _add_bytes(tar, "models/silero_vad.onnx", b"model-bytes")
            _add_bytes(tar, "models/SHA256SUMS", b"")
        data = buf.getvalue()
        (self.stub_src / ASSETS_NAME).write_bytes(data)
        return _sha256(data)

    def _write_sums(self, ota_sha: str | None = None, fw_sha: str | None = None) -> None:
        entries = {
            OTA_NAME: ota_sha if ota_sha is not None else self.ota_sha,
            FIRMWARE_NAME: fw_sha if fw_sha is not None else self.fw_sha,
        }
        lines = [f"{entries[name]}  {name}" for name in sorted(entries)]
        (self.stub_src / "SHA256SUMS").write_text("\n".join(lines) + "\n", encoding="utf-8")

    def _write_assets_sha(self, assets_sha: str | None = None) -> None:
        value = assets_sha if assets_sha is not None else self.assets_sha
        (self.stub_src / f"{ASSETS_NAME}.sha256").write_text(
            f"{value}  {ASSETS_NAME}\n", encoding="utf-8")

    def _write_dep_shims(self, candidate: str) -> None:
        """Install dpkg/apt-cache/sudo/apt-get shims for a hermetic install_deps.

        为 install_deps 提供 dpkg/apt-cache/sudo/apt-get 桩，避免真实网络或 apt。
        """
        dpkg = self.stub_bin / "dpkg"
        dpkg.write_text(textwrap.dedent("""\
            #!/usr/bin/env bash
            # Only the avahi packages look missing so install_deps reaches the
            # apt-update path without pretending the whole stack is absent.
            case "${2:-}" in
                avahi-daemon|avahi-utils) exit 1 ;;
                *) exit 0 ;;
            esac
        """), encoding="utf-8")
        dpkg.chmod(0o755)

        apt_cache = self.stub_bin / "apt-cache"
        apt_cache.write_text(
            "#!/usr/bin/env bash\nprintf '%s\\n' " + repr(candidate) + "\n",
            encoding="utf-8")
        apt_cache.chmod(0o755)

        sudo = self.stub_bin / "sudo"
        sudo.write_text("#!/usr/bin/env bash\nexec \"$@\"\n", encoding="utf-8")
        sudo.chmod(0o755)

        apt_get = self.stub_bin / "apt-get"
        apt_get.write_text(
            "#!/usr/bin/env bash\nprintf '%s\\n' \"apt-get $*\" >> \"${APT_LOG:?}\"\n",
            encoding="utf-8")
        apt_get.chmod(0o755)

    # --- runner -------------------------------------------------------------

    def _env(self, extra: dict | None = None) -> dict:
        env = {k: v for k, v in os.environ.items()
               if not k.startswith("IIR_") and k != "BASH_ENV"}
        env.update({
            "HOME": str(self.home),
            "XDG_CONFIG_HOME": str(self.cfg),
            "IIR_OTA_ROOT": str(self.root),
            "IIR_BOOTSTRAP_BUNDLE_DIR": self.bundle.as_posix(),
            "IIR_BOOTSTRAP_WORK_DIR": str(self.work),
            "IIR_BOOTSTRAP_CURL": str(self.stub_bin / "curl"),
            "IIR_BOOTSTRAP_SKIP_PLATFORM_CHECK": "1",
            "IIR_BOOTSTRAP_SKIP_DEPS": "1",
            "IIR_TEST_PROVISION_MARKER": str(self.provision_marker),
            "STUB_SRC": str(self.stub_src),
            "STUB_LOG": str(self.stub_log),
            "PATH": f"{self.stub_bin}:{env.get('PATH', '')}",
        })
        if extra:
            env.update({k: str(v) for k, v in extra.items()})
        return env

    def _run(self, *args: str, extra_env: dict | None = None,
             script: Path = BOOTSTRAP) -> subprocess.CompletedProcess:
        return subprocess.run(
            ["bash", str(script), *args],
            cwd=str(self.tmp), env=self._env(extra_env),
            capture_output=True, text=True, timeout=120, check=False)

    # --- tests --------------------------------------------------------------

    def test_help_exits_zero(self) -> None:
        result = self._run("--help")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Usage:", result.stdout)

    def test_invalid_mode_exit_2(self) -> None:
        result = self._run("--mode", "bogus", "--version", VERSION, "--dry-run")
        self.assertEqual(result.returncode, 2, result.stderr)

    def test_invalid_version_exit_2(self) -> None:
        result = self._run("--version", "1.2", "--dry-run")
        self.assertEqual(result.returncode, 2, result.stderr)

    def test_dry_run_install_prints_urls(self) -> None:
        result = self._run("--version", f"v{VERSION}", "--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(f"version: {VERSION}", result.stdout)
        self.assertIn(f"tag: {TAG}", result.stdout)
        self.assertIn("mode: install", result.stdout)
        self.assertIn(
            f"{DEFAULT_BASE}/{TAG}/{OTA_NAME}", result.stdout)
        self.assertIn(
            f"{DEFAULT_BASE}/{TAG}/SHA256SUMS", result.stdout)
        self.assertIn(
            f"{DEFAULT_BASE}/{TAG}/latest.json", result.stdout)
        self.assertIn(
            f"{DEFAULT_BASE}/{ASSETS_TAG}/{ASSETS_NAME}", result.stdout)
        self.assertIn(
            f"{DEFAULT_BASE}/{ASSETS_TAG}/{ASSETS_NAME}.sha256", result.stdout)
        self.assertFalse(self.work.exists() and any(self.work.iterdir()))

    def test_dry_run_upgrade_when_current_exists(self) -> None:
        (self.root / "current").mkdir()
        result = self._run("--version", VERSION, "--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("mode: upgrade", result.stdout)
        self.assertIn("<redacted>", result.stdout)

    def test_mirror_prefix_applied(self) -> None:
        mirror = "https://mirror.example/rel/"
        result = self._run("--version", VERSION, "--mirror", mirror, "--dry-run")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(f"https://mirror.example/rel/{TAG}/{OTA_NAME}", result.stdout)
        self.assertIn(
            f"https://mirror.example/rel/{ASSETS_TAG}/{ASSETS_NAME}", result.stdout)

    def test_latest_lookup_uses_final_cli_proxy(self) -> None:
        latest_api = f"https://api.github.com/repos/{REPO}/releases/latest"
        (self.stub_src / "latest").write_text(json.dumps({"tag_name": TAG}), encoding="utf-8")
        initial = "http://first.example:8080"
        final = "socks5h://final.example:1080"
        cases = (
            ((), []),
            (("--proxy", initial), [initial]),
            (("--proxy", initial, f"--proxy={final}"), [final]),
            (("--proxy", initial, "--proxy="), []),
        )
        for args, proxies in cases:
            with self.subTest(args=args):
                self.stub_log.write_text("", encoding="utf-8")
                result = self._run("--dry-run", *args)
                self.assertEqual(result.returncode, 0, result.stderr)
                self.assertIn(f"tag: {TAG}", result.stdout)
                calls = self.stub_log.read_text(encoding="utf-8").splitlines()
                self.assertEqual(calls, ["\t".join([f"GET {latest_api}", *proxies])])

    def test_sha256_mismatch_aborts_and_cleans_up(self) -> None:
        self._write_sums(ota_sha="0" * 64)
        result = self._run("--version", VERSION, "--mode", "install")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("SHA-256 mismatch", result.stderr)
        self.assertFalse((self.work / OTA_NAME).exists())
        self.assertEqual(list(self.work.glob("*.part")), [])
        self.assertFalse((self.bundle / "releases").exists())

    def test_install_auto_assembles_bundle_and_launches(self) -> None:
        # Named-file checksum output escapes newlines on Unix and backslashes in Windows paths.
        self.work = self.tmp / ("work\ncache" if os.name == "posix" else "work cache")
        standalone = self.tmp / BOOTSTRAP.name
        shutil.copyfile(BOOTSTRAP, standalone)
        result = self._run("--version", VERSION, "--mode", "auto", script=standalone)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("fake-provision-ok", result.stdout)

        release = self.bundle / "releases" / VERSION
        self.assertTrue((release / "deploy" / "health.sh").is_file())
        self.assertTrue((release / "Master" / "iir_common" / "__init__.py").is_file())
        self.assertTrue((self.bundle / "third_party" / "mediamtx" / "mediamtx").is_file())
        self.assertTrue((self.bundle / "third_party" / "caddy" / "caddy").is_file())
        self.assertTrue(os.access(self.bundle / "third_party" / "mediamtx" / "mediamtx", os.X_OK))
        self.assertTrue((self.bundle / "models" / "silero_vad.onnx").is_file())
        self.assertEqual(
            (self.bundle / "firmware" / FIRMWARE_NAME).read_bytes(), b"firmware-bytes")
        self.assertTrue((self.bundle / "wheelhouse").is_dir())

        manifest = json.loads((self.bundle / "manifest.json").read_text(encoding="utf-8"))
        self.assertEqual(manifest["schema_version"], 1)
        self.assertEqual(manifest["bundle_format"], "iir-usb-bundle")
        self.assertEqual(manifest["release_version"], VERSION)
        self.assertEqual(manifest["entries"]["release_tree"], f"releases/{VERSION}")
        self.assertEqual(manifest["entries"]["venv"], "")
        self.assertEqual(manifest["entries"]["wheelhouse"], "wheelhouse")
        self.assertEqual(
            manifest["entries"]["firmware"], f"firmware/{FIRMWARE_NAME}")

        marker = self.provision_marker.read_text(encoding="utf-8").splitlines()
        self.assertIn("--bundle-dir", marker)
        marker_dir = marker[marker.index("--bundle-dir") + 1]
        self.assertEqual(Path(marker_dir), self.bundle)

        check = subprocess.run(
            ["bash", str(DEPLOY_DIR / "provision-robot.sh"), "--dry-run",
             "--bundle-dir", str(self.bundle), "--root", str(self.root),
             "--state-dir", str(self.tmp / "state"), "--config-dir", str(self.cfg)],
            cwd=self.tmp, env=self._env(), capture_output=True, text=True, timeout=120, check=False,
        )
        self.assertEqual(check.returncode, 0, check.stderr)
        self.assertIn(f"release {VERSION})", check.stdout)

    def test_ros_source_skipped_when_package_already_installable(self) -> None:
        self._write_dep_shims("  Candidate: 1.4.2-1ubuntu1")
        keyring = self.tmp / "ros-keyring.gpg"
        sources = self.tmp / "ros2.sources"
        result = self._run(
            "--version", VERSION, "--mode", "auto",
            extra_env={
                "IIR_BOOTSTRAP_SKIP_DEPS": "0",
                "IIR_ROS_KEYRING": keyring,
                "IIR_ROS_KEYRING_DIR": self.tmp / "keyrings",
                "IIR_ROS_SOURCES": sources,
                "APT_LOG": self.tmp / "apt.log",
            })
        self.assertEqual(result.returncode, 0, result.stderr)
        # A valid candidate must not trigger any ROS source/key write.
        self.assertFalse(sources.exists())
        self.assertFalse(keyring.exists())
        self.assertNotIn("mirrors.tuna", result.stderr)

    def test_ros_source_configured_when_candidate_missing(self) -> None:
        self._write_dep_shims("  Candidate: (none)")
        keyring = self.tmp / "ros-keyring.gpg"
        sources = self.tmp / "ros2.sources"
        apt_log = self.tmp / "apt.log"
        result = self._run(
            "--version", VERSION, "--mode", "auto",
            extra_env={
                "IIR_BOOTSTRAP_SKIP_DEPS": "0",
                "IIR_ROS_KEYRING": keyring,
                "IIR_ROS_KEYRING_DIR": self.tmp / "keyrings",
                "IIR_ROS_SOURCES": sources,
                "APT_LOG": apt_log,
            })
        self.assertEqual(result.returncode, 0, result.stderr)
        body = sources.read_text(encoding="utf-8")
        self.assertIn("Types: deb", body)
        self.assertIn("URIs: https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu", body)
        self.assertIn("Suites: jammy", body)
        self.assertIn("Components: main", body)
        self.assertIn("Architectures: arm64", body)
        self.assertIn(f"Signed-By: {keyring}", body)
        self.assertEqual(keyring.read_bytes(), b"fake-ros-key\n")
        self.assertIn("apt-get update", apt_log.read_text(encoding="utf-8"))

    def test_upgrade_calls_ota_endpoints_without_leaking_token(self) -> None:
        (self.root / "current").mkdir()
        env_dir = self.cfg / "iir"
        env_dir.mkdir()
        secret = "super-secret-token"
        (env_dir / "wp5.env").write_text(
            f"IIR_ADMIN_TOKEN={secret}\n", encoding="utf-8")

        result = self._run("--version", VERSION, "--mode", "upgrade")
        self.assertEqual(result.returncode, 0, result.stderr)
        combined = result.stdout + result.stderr
        self.assertNotIn(secret, combined)
        self.assertIn("pkg-test-1", combined)

        log = self.stub_log.read_text(encoding="utf-8")
        self.assertIn("/api/ota/status", log)
        self.assertIn(f"POST http://127.0.0.1:8090/api/ota/upload", log)
        self.assertIn(f"POST http://127.0.0.1:8090/api/ota/apply", log)


if __name__ == "__main__":
    unittest.main()
