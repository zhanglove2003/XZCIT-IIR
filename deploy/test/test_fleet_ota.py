"""Unit tests for scripts/fleet_ota.py using a local mock OTA HTTP server.
使用本地 mock OTA HTTP 服务对 scripts/fleet_ota.py 的单元测试。

The real CLI module is executed in-process (fleet_ota.main) so that its HTTP
interactions against a standard-library http.server can be asserted without
touching any real robot.
真实 CLI 模块以进程内方式执行（fleet_ota.main），其针对标准库 http.server 的
HTTP 交互可被断言，无需接触任何真实机器人。
"""

from __future__ import annotations

import argparse
import contextlib
import importlib.util
import io
import json
import ssl
import threading
import urllib.error
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

SCRIPTS_DIR = Path(__file__).resolve().parents[2] / "scripts"

# Load the module under test directly from its path; it is a script, not a package.
# 直接按路径加载被测模块；它是脚本而非包。
_SPEC = importlib.util.spec_from_file_location("fleet_ota", SCRIPTS_DIR / "fleet_ota.py")
fleet_ota = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(fleet_ota)

VALID_ROBOT = {
    "name": "robot-1",
    "base_url": "http://127.0.0.1:1",
    "admin_token_env": "FLEET_TEST_TOKEN",
}


# ---------------------------------------------------------------------------
# Mock OTA service / mock OTA 服务
# ---------------------------------------------------------------------------

def _default_interlocks():
    """Return all gate locks passed by default.
    默认返回全部门控互锁均通过。
    """
    return [
        {"lock_id": "LOCK-1", "name": "estop", "passed": True, "detail": ""},
        {"lock_id": "LOCK-2", "name": "lidar", "passed": True, "detail": ""},
        {"lock_id": "LOCK-3", "name": "camera", "passed": True, "detail": ""},
    ]


class MockOtaServer:
    """Tiny OTA HTTP server keyed by the first path segment (robot name).
    以路径首段（机器人名）为键的轻量 OTA HTTP 服务。
    """

    def __init__(self):
        self.state = {}
        self.requests = []
        self._guard = threading.Lock()
        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), self._handler())
        self.port = self.httpd.server_address[1]
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)

    def configure(self, robot, **overrides):
        cfg = {
            "status_code": 200,
            "busy": False,
            "interlocks": _default_interlocks(),
            "upload_code": 200,
            "upload_body": {"package_id": "pkg-%s" % robot},
            "apply_code": 200,
            "apply_status": "SUCCESS",
            "rollback_code": 200,
        }
        cfg.update(overrides)
        self.state[robot] = cfg

    def url(self, robot):
        return "http://127.0.0.1:%d/%s" % (self.port, robot)

    def start(self):
        self.thread.start()
        return self

    def stop(self):
        self.httpd.shutdown()
        self.httpd.server_close()
        self.thread.join(timeout=5)

    def _record(self, robot, method, path):
        with self._guard:
            self.requests.append((robot, method, path))

    def calls(self, robot, suffix):
        """Return recorded requests for a robot whose path ends with suffix.
        返回某机器人路径以 suffix 结尾的已记录请求。
        """
        with self._guard:
            return [req for req in self.requests if req[0] == robot and req[2].endswith(suffix)]

    def _handler(self):
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def _robot(self):
                parts = self.path.split("/")
                return parts[1] if len(parts) > 1 else ""

            def _send(self, code, payload):
                body = json.dumps(payload).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                robot = self._robot()
                outer._record(robot, "GET", self.path)
                cfg = outer.state.get(robot, {})
                if not self.path.endswith("/api/ota/status"):
                    self._send(404, {"error": "not found"})
                    return
                if cfg.get("status_code", 200) != 200:
                    self._send(cfg["status_code"], {"error": "unavailable"})
                    return
                self._send(200, {
                    "busy": cfg.get("busy", False),
                    "interlocks": cfg.get("interlocks", _default_interlocks()),
                })

            def do_POST(self):
                robot = self._robot()
                length = int(self.headers.get("Content-Length") or 0)
                if length:
                    self.rfile.read(length)
                outer._record(robot, "POST", self.path)
                cfg = outer.state.get(robot, {})
                if self.path.endswith("/api/ota/upload"):
                    code = cfg.get("upload_code", 200)
                    body = cfg.get("upload_body", {}) if code == 200 else {"error": "upload failed"}
                    self._send(code, body)
                elif self.path.endswith("/api/ota/apply"):
                    code = cfg.get("apply_code", 200)
                    if code == 200:
                        self._send(200, {
                            "job_id": "job-1",
                            "scope": "all",
                            "status": cfg.get("apply_status", "SUCCESS"),
                        })
                    else:
                        self._send(code, {"error": "apply failed"})
                elif self.path.endswith("/api/ota/rollback"):
                    code = cfg.get("rollback_code", 200)
                    self._send(code, {"status": "ROLLED_BACK" if code == 200 else "ERROR"})
                else:
                    self._send(404, {"error": "not found"})

        return Handler


@pytest.fixture()
def ota_server():
    server = MockOtaServer().start()
    try:
        yield server
    finally:
        server.stop()


# ---------------------------------------------------------------------------
# Helpers / 辅助函数
# ---------------------------------------------------------------------------

def _run_cli(argv):
    """Invoke the real CLI in-process, capturing stdout and its exit code.
    在进程内调用真实 CLI，捕获标准输出与退出码。
    """
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        code = fleet_ota.main(argv)
    return code, out.getvalue()


def _write_package(tmp_path):
    package = tmp_path / "xzcit-iir-ota-test.tar.gz"
    package.write_bytes(b"\x1f\x8b mock package payload")
    return package


def _write_manifest(tmp_path, robots, package, defaults=None):
    doc = {"schema_version": 1, "package": str(package), "robots": robots}
    if defaults is not None:
        doc["defaults"] = defaults
    path = tmp_path / "fleet.json"
    path.write_text(json.dumps(doc), encoding="utf-8")
    return str(path)


def _robot(name, base_url, token_env):
    return {"name": name, "base_url": base_url, "admin_token_env": token_env}


def _robot_token_env(name):
    return "FLEET_TOK_" + name.upper().replace("-", "_")


def _options(package):
    return fleet_ota.Options(
        package=str(package),
        scope="all",
        timeout_s=1.0,
        poll_interval_s=0.0,
        max_parallel=1,
        insecure=False,
    )


def _status_bytes(**overrides):
    payload = {"busy": False, "interlocks": _default_interlocks()}
    payload.update(overrides)
    return json.dumps(payload).encode("utf-8")


# ---------------------------------------------------------------------------
# End-to-end CLI flows through the mock HTTP service
# 通过 mock HTTP 服务的端到端 CLI 流程
# ---------------------------------------------------------------------------

def test_canary_success_then_all_robots_success(tmp_path, ota_server, monkeypatch):
    """Canary succeeds first, then every other robot succeeds (all SUCCESS).
    金丝雀先行成功，随后其余车全部成功（全部 SUCCESS）。
    """
    package = _write_package(tmp_path)
    names = ["robot-canary", "robot-b", "robot-c"]
    robots = []
    for name in names:
        ota_server.configure(name)
        token_env = _robot_token_env(name)
        monkeypatch.setenv(token_env, "secret-" + name)
        robots.append(_robot(name, ota_server.url(name), token_env))
    manifest = _write_manifest(tmp_path, robots, package, {"max_parallel": 2})

    code, out = _run_cli(["--fleet", manifest, "--canary", "robot-canary", "--json"])

    assert code == 0
    records = json.loads(out)
    assert [row["robot"] for row in records][0] == "robot-canary"
    assert {row["robot"] for row in records} == set(names)
    assert all(row["result"] == "SUCCESS" for row in records)
    assert all(row["package_id"].startswith("pkg-") for row in records)
    # Canary must be applied before any other robot is contacted.
    # 金丝雀必须先于其它车被 apply。
    apply_order = [req[0] for req in ota_server.requests if req[2].endswith("/api/ota/apply")]
    assert apply_order[0] == "robot-canary"
    for name in names:
        assert len(ota_server.calls(name, "/api/ota/upload")) == 1


def test_lock1_not_passed_skips_gate_without_upload(tmp_path, ota_server, monkeypatch):
    """LOCK-1 not passed => SKIPPED_GATE and no upload request is sent.
    LOCK-1 不通过 => 记 SKIPPED_GATE 且不发送 upload 请求。
    """
    package = _write_package(tmp_path)
    name = "robot-gate"
    blocked = [
        {"lock_id": "LOCK-1", "name": "estop", "passed": False},
        {"lock_id": "LOCK-2", "name": "lidar", "passed": True},
        {"lock_id": "LOCK-3", "name": "camera", "passed": True},
    ]
    ota_server.configure(name, interlocks=blocked)
    token_env = _robot_token_env(name)
    monkeypatch.setenv(token_env, "tok")
    manifest = _write_manifest(tmp_path, [_robot(name, ota_server.url(name), token_env)], package)

    code, out = _run_cli(["--fleet", manifest, "--no-canary", "--json"])

    records = json.loads(out)
    assert code == 0
    assert records[0]["result"] == "SKIPPED_GATE"
    assert "LOCK-1" in records[0]["message"]
    assert ota_server.calls(name, "/api/ota/upload") == []
    assert ota_server.calls(name, "/api/ota/apply") == []


def test_status_non_200_skips_gate(tmp_path, ota_server, monkeypatch):
    """A non-200 status response is folded into SKIPPED_GATE.
    非 200 状态响应被折叠为 SKIPPED_GATE。
    """
    package = _write_package(tmp_path)
    name = "robot-down"
    ota_server.configure(name, status_code=503)
    token_env = _robot_token_env(name)
    monkeypatch.setenv(token_env, "tok")
    manifest = _write_manifest(tmp_path, [_robot(name, ota_server.url(name), token_env)], package)

    code, out = _run_cli(["--fleet", manifest, "--no-canary", "--json"])

    records = json.loads(out)
    assert code == 0
    assert records[0]["result"] == "SKIPPED_GATE"
    assert "status HTTP 503" in records[0]["message"]
    assert ota_server.calls(name, "/api/ota/upload") == []


@pytest.mark.parametrize("interlocks", [42, [{"lock_id": ["LOCK-1"], "passed": True}]])
def test_malformed_interlocks_skip_only_the_affected_robot(tmp_path, ota_server, monkeypatch, interlocks):
    package = _write_package(tmp_path)
    ota_server.configure("bad-status", interlocks=interlocks)
    ota_server.configure("healthy")
    robots = []
    for name in ("bad-status", "healthy"):
        token_env = _robot_token_env(name)
        monkeypatch.setenv(token_env, "tok")
        robots.append(_robot(name, ota_server.url(name), token_env))
    manifest = _write_manifest(tmp_path, robots, package)

    code, out = _run_cli(["--fleet", manifest, "--no-canary", "--json"])

    assert code == 0
    assert [(row["robot"], row["result"]) for row in json.loads(out)] == [
        ("bad-status", "SKIPPED_GATE"), ("healthy", "SUCCESS"),
    ]
    assert ota_server.calls("bad-status", "/api/ota/upload") == []
    assert ota_server.calls("bad-status", "/api/ota/apply") == []
    assert ota_server.calls("bad-status", "/api/ota/rollback") == []
    assert len(ota_server.calls("healthy", "/api/ota/apply")) == 1


def test_apply_failure_triggers_rollback(tmp_path, ota_server, monkeypatch):
    """Apply failure triggers POST /api/ota/rollback and records ROLLED_BACK.
    apply 失败后自动 POST /api/ota/rollback 并记 ROLLED_BACK。
    """
    package = _write_package(tmp_path)
    name = "robot-applyfail"
    ota_server.configure(name, apply_code=500)
    token_env = _robot_token_env(name)
    monkeypatch.setenv(token_env, "tok")
    manifest = _write_manifest(tmp_path, [_robot(name, ota_server.url(name), token_env)], package)

    code, out = _run_cli(["--fleet", manifest, "--no-canary", "--json"])

    records = json.loads(out)
    assert code == 1
    assert records[0]["result"] == "ROLLED_BACK"
    assert "rolled back" in records[0]["message"]
    assert len(ota_server.calls(name, "/api/ota/rollback")) == 1


def test_rollback_failure_records_error(tmp_path, ota_server, monkeypatch):
    """Apply failure plus rollback failure is classified as ERROR.
    apply 失败且回滚亦失败时归类为 ERROR。
    """
    package = _write_package(tmp_path)
    name = "robot-bothfail"
    ota_server.configure(name, apply_code=500, rollback_code=500)
    token_env = _robot_token_env(name)
    monkeypatch.setenv(token_env, "tok")
    manifest = _write_manifest(tmp_path, [_robot(name, ota_server.url(name), token_env)], package)

    code, out = _run_cli(["--fleet", manifest, "--no-canary", "--json"])

    records = json.loads(out)
    assert code == 1
    assert records[0]["result"] == "ERROR"
    assert "rollback HTTP 500" in records[0]["message"]
    assert len(ota_server.calls(name, "/api/ota/rollback")) == 1


def test_upload_http_failure_marks_upload_failed(tmp_path, ota_server, monkeypatch):
    """A failed upload response is recorded as UPLOAD_FAILED.
    upload 失败响应记为 UPLOAD_FAILED。
    """
    package = _write_package(tmp_path)
    name = "robot-uploadfail"
    ota_server.configure(name, upload_code=500)
    token_env = _robot_token_env(name)
    monkeypatch.setenv(token_env, "tok")
    manifest = _write_manifest(tmp_path, [_robot(name, ota_server.url(name), token_env)], package)

    code, out = _run_cli(["--fleet", manifest, "--no-canary", "--json"])

    records = json.loads(out)
    assert code == 1
    assert records[0]["result"] == "UPLOAD_FAILED"
    assert "upload HTTP 500" in records[0]["message"]
    assert ota_server.calls(name, "/api/ota/apply") == []


def test_upload_200_without_package_id_marks_upload_failed(tmp_path, ota_server, monkeypatch):
    """A 200 upload response without package_id still counts as UPLOAD_FAILED.
    200 但缺少 package_id 的 upload 仍记为 UPLOAD_FAILED。
    """
    package = _write_package(tmp_path)
    name = "robot-noid"
    ota_server.configure(name, upload_body={})
    token_env = _robot_token_env(name)
    monkeypatch.setenv(token_env, "tok")
    manifest = _write_manifest(tmp_path, [_robot(name, ota_server.url(name), token_env)], package)

    code, out = _run_cli(["--fleet", manifest, "--no-canary", "--json"])

    records = json.loads(out)
    assert code == 1
    assert records[0]["result"] == "UPLOAD_FAILED"
    assert "upload HTTP 200" in records[0]["message"]


def test_canary_failure_aborts_and_skips_others(tmp_path, ota_server, monkeypatch):
    """A failing canary aborts the run and never contacts the other robots.
    金丝雀失败即中止，且不推送其余车。
    """
    package = _write_package(tmp_path)
    canary = "robot-canary"
    others = ["robot-x", "robot-y"]
    ota_server.configure(canary, apply_code=500)
    for name in [canary] + others:
        token_env = _robot_token_env(name)
        monkeypatch.setenv(token_env, "tok")
    for name in others:
        ota_server.configure(name)
    robots = [_robot(canary, ota_server.url(canary), _robot_token_env(canary))]
    robots += [_robot(name, ota_server.url(name), _robot_token_env(name)) for name in others]
    manifest = _write_manifest(tmp_path, robots, package, {"max_parallel": 2})

    code, out = _run_cli(["--fleet", manifest, "--canary", canary, "--json"])

    records = json.loads(out)
    assert code == 1
    assert len(records) == 1
    assert records[0]["robot"] == canary
    assert records[0]["result"] == "ROLLED_BACK"
    for name in others:
        assert ota_server.calls(name, "/api/ota/status") == []
        assert ota_server.calls(name, "/api/ota/upload") == []


def test_no_canary_insecure_table_output(tmp_path, ota_server, monkeypatch):
    """--no-canary --insecure pushes all robots and prints the table form.
    --no-canary --insecure 并发推送全部车并打印表格形式。
    """
    package = _write_package(tmp_path)
    names = ["robot-a", "robot-b"]
    robots = []
    for name in names:
        ota_server.configure(name)
        token_env = _robot_token_env(name)
        monkeypatch.setenv(token_env, "tok")
        robots.append(_robot(name, ota_server.url(name), token_env))
    manifest = _write_manifest(tmp_path, robots, package, {"max_parallel": 2})

    code, out = _run_cli(["--fleet", manifest, "--no-canary", "--insecure"])

    assert code == 0
    assert "robot" in out and "result" in out and "package_id" in out
    for name in names:
        assert name in out
        assert len(ota_server.calls(name, "/api/ota/upload")) == 1


def test_dry_run_json_plan_sends_no_requests(tmp_path, ota_server, monkeypatch):
    """--dry-run --json prints the plan and performs no HTTP requests.
    --dry-run --json 打印计划且不发起任何 HTTP 请求。
    """
    package = _write_package(tmp_path)
    names = ["robot-canary", "robot-b"]
    robots = []
    for name in names:
        token_env = _robot_token_env(name)
        monkeypatch.setenv(token_env, "tok")
        robots.append(_robot(name, ota_server.url(name), token_env))
    manifest = _write_manifest(tmp_path, robots, package)

    code, out = _run_cli([
        "--fleet", manifest, "--canary", "robot-canary", "--dry-run", "--json",
    ])

    plan = json.loads(out)
    assert code == 0
    assert plan["dry_run"] is True
    assert plan["canary"] == "robot-canary"
    assert plan["robots"] == names
    assert plan["scope"] == "all"
    assert ota_server.requests == []


def test_dry_run_table_plan(tmp_path, ota_server, monkeypatch):
    """--dry-run without --json prints a human-readable plan.
    --dry-run 不带 --json 时打印人类可读计划。
    """
    package = _write_package(tmp_path)
    name = "robot-solo"
    token_env = _robot_token_env(name)
    monkeypatch.setenv(token_env, "tok")
    manifest = _write_manifest(tmp_path, [_robot(name, ota_server.url(name), token_env)], package)

    code, out = _run_cli(["--fleet", manifest, "--dry-run"])

    assert code == 0
    assert "DRY-RUN plan" in out
    assert name in out
    assert "<none>" in out
    assert ota_server.requests == []


def test_unknown_canary_exits_2(tmp_path, capsys):
    """An unknown --canary name is rejected with exit code 2.
    未知 --canary 名被拒绝并返回退出码 2。
    """
    package = _write_package(tmp_path)
    manifest = _write_manifest(tmp_path, [dict(VALID_ROBOT)], package)

    code = fleet_ota.main(["--fleet", manifest, "--canary", "ghost"])

    assert code == 2
    assert "unknown canary robot" in capsys.readouterr().err


# ---------------------------------------------------------------------------
# Manifest validation / 清单校验
# ---------------------------------------------------------------------------

def test_load_manifest_missing_file(tmp_path):
    with pytest.raises(fleet_ota.ManifestError) as excinfo:
        fleet_ota.load_manifest(str(tmp_path / "absent.json"))
    assert "manifest not found" in str(excinfo.value)


def test_load_manifest_valid_defaults_null(tmp_path):
    """Valid manifest with defaults:null returns robots, empty defaults, package.
    合法清单（defaults:null）返回 robots、空 defaults 与 package。
    """
    doc = {
        "schema_version": 1,
        "package": "pkg.tar.gz",
        "defaults": None,
        "robots": [dict(VALID_ROBOT)],
    }
    path = tmp_path / "fleet.json"
    path.write_text(json.dumps(doc), encoding="utf-8")

    robots, defaults, package = fleet_ota.load_manifest(str(path))

    assert defaults == {}
    assert package == "pkg.tar.gz"
    assert len(robots) == 1
    assert robots[0].name == "robot-1"
    assert robots[0].verify_tls is True


@pytest.mark.parametrize(
    "payload, needle",
    [
        ("this is not json", "cannot read manifest"),
        (json.dumps([]), "root must be a JSON object"),
        (json.dumps({"schema_version": 2, "package": "p", "robots": [VALID_ROBOT]}),
         "unsupported schema_version"),
        (json.dumps({"schema_version": 1, "robots": [VALID_ROBOT]}),
         "package must be a non-empty string"),
        (json.dumps({"schema_version": 1, "package": "p", "defaults": [], "robots": [VALID_ROBOT]}),
         "defaults must be a JSON object"),
        (json.dumps({"schema_version": 1, "package": "p", "robots": []}),
         "robots must be a non-empty list"),
        (json.dumps({"schema_version": 1, "package": "p", "robots": ["oops"]}),
         "each robot entry must be a JSON object"),
        (json.dumps({"schema_version": 1, "package": "p", "robots": [
            {"base_url": "http://h:1", "admin_token_env": "T"}]}),
         "robot.name is required"),
        (json.dumps({"schema_version": 1, "package": "p", "robots": [VALID_ROBOT, dict(VALID_ROBOT)]}),
         "duplicate robot name"),
        (json.dumps({"schema_version": 1, "package": "p", "robots": [
            {"name": "r", "base_url": "ftp://h", "admin_token_env": "T"}]}),
         "invalid base_url"),
        (json.dumps({"schema_version": 1, "package": "p", "robots": [
            {"name": "r", "base_url": "http://h:1"}]}),
         "admin_token_env is required"),
        (json.dumps({"schema_version": 1, "package": "p", "robots": [
            {"name": "r", "base_url": "http://h:1", "admin_token_env": "T", "verify_tls": "yes"}]}),
         "verify_tls must be boolean"),
    ],
)
def test_load_manifest_rejects_invalid(tmp_path, payload, needle):
    path = tmp_path / "fleet.json"
    path.write_text(payload, encoding="utf-8")
    with pytest.raises(fleet_ota.ManifestError) as excinfo:
        fleet_ota.load_manifest(str(path))
    assert needle in str(excinfo.value)


# ---------------------------------------------------------------------------
# Options resolution / 参数解析
# ---------------------------------------------------------------------------

def _args(**overrides):
    base = {
        "package": None,
        "scope": None,
        "timeout": None,
        "poll_interval": None,
        "max_parallel": None,
        "insecure": False,
    }
    base.update(overrides)
    return argparse.Namespace(**base)


def test_build_options_uses_defaults():
    options = fleet_ota.build_options({}, "pkg.tar.gz", _args())
    assert options.package == "pkg.tar.gz"
    assert options.scope == "all"
    assert options.timeout_s == 60.0
    assert options.poll_interval_s == 2.0
    assert options.max_parallel == 4
    assert options.insecure is False


def test_build_options_cli_overrides_manifest():
    defaults = {"scope": "master", "timeout_s": 99, "poll_interval_s": 9, "max_parallel": 8}
    args = _args(package="override.tar.gz", scope="firmware", timeout=5.0,
                 poll_interval=1.5, max_parallel=3, insecure=True)
    options = fleet_ota.build_options(defaults, "pkg.tar.gz", args)
    assert options.package == "override.tar.gz"
    assert options.scope == "firmware"
    assert options.timeout_s == 5.0
    assert options.poll_interval_s == 1.5
    assert options.max_parallel == 3
    assert options.insecure is True


@pytest.mark.parametrize(
    "defaults, args, needle",
    [
        ({"scope": "bogus"}, _args(), "invalid scope"),
        ({}, _args(timeout="not-a-number"), "must be numeric"),
        ({}, _args(max_parallel=0), "max_parallel must be >= 1"),
        ({}, _args(timeout=0), "timeout must be > 0"),
        ({}, _args(poll_interval=-1), "poll_interval must be >= 0"),
    ],
)
def test_build_options_rejects_invalid(defaults, args, needle):
    with pytest.raises(fleet_ota.ManifestError) as excinfo:
        fleet_ota.build_options(defaults, "pkg.tar.gz", args)
    assert needle in str(excinfo.value)


# ---------------------------------------------------------------------------
# Gate and exit code helpers / 门控与退出码辅助
# ---------------------------------------------------------------------------

def test_gate_invalid_json():
    ok, reason = fleet_ota._gate(b"not-json")
    assert ok is False
    assert reason == "invalid status json"


def test_gate_busy():
    ok, reason = fleet_ota._gate(_status_bytes(busy=True))
    assert ok is False
    assert reason == "agent busy"


def test_gate_missing_lock():
    body = json.dumps({
        "busy": False,
        "interlocks": [
            {"lock_id": "LOCK-1", "passed": True},
            {"lock_id": "LOCK-2", "passed": True},
        ],
    }).encode("utf-8")
    ok, reason = fleet_ota._gate(body)
    assert ok is False
    assert reason == "LOCK-3 not passed"


def test_exit_code_skipped_gate_is_not_failure():
    assert fleet_ota._exit_code([{"result": "SKIPPED_GATE"}], False) == 0


def test_exit_code_failures_and_abort():
    assert fleet_ota._exit_code([{"result": "UPLOAD_FAILED"}], False) == 1
    assert fleet_ota._exit_code([{"result": "ROLLED_BACK"}], False) == 1
    assert fleet_ota._exit_code([{"result": "ERROR"}], False) == 1
    assert fleet_ota._exit_code([], True) == 1


def test_ssl_context_insecure_disables_verification():
    context = fleet_ota._ssl_context(False)
    assert context.check_hostname is False
    assert context.verify_mode == ssl.CERT_NONE


# ---------------------------------------------------------------------------
# Polling / 轮询
# ---------------------------------------------------------------------------

class _FakeClock:
    """Deterministic monotonic clock for poll timeout testing.
    用于轮询超时测试的确定性单调时钟。
    """

    def __init__(self, step=0.5):
        self.value = 0.0
        self.step = step
        self.slept = []

    def monotonic(self):
        self.value += self.step
        return self.value

    def sleep(self, seconds):
        self.slept.append(seconds)


def test_poll_until_idle_returns_empty_when_idle(monkeypatch):
    monkeypatch.setattr(fleet_ota, "_request", lambda *a, **k: (200, _status_bytes()))
    assert fleet_ota._poll_until_idle("http://h", "t", True, 1.0, 0.1) == ""


def test_poll_until_idle_times_out(monkeypatch):
    clock = _FakeClock(step=0.5)
    monkeypatch.setattr(fleet_ota, "time", clock)
    monkeypatch.setattr(fleet_ota, "_request", lambda *a, **k: (200, _status_bytes(busy=True)))

    message = fleet_ota._poll_until_idle("http://h", "t", True, 1.0, 0.1)

    assert message == "; poll timeout"
    assert clock.slept  # at least one sleep happened before timeout


# ---------------------------------------------------------------------------
# process_robot unit branches / process_robot 分支单测
# ---------------------------------------------------------------------------

def test_process_robot_missing_token_env(tmp_path, monkeypatch):
    monkeypatch.delenv("FLEET_ABSENT_TOKEN", raising=False)
    robot = fleet_ota.Robot(
        name="r", base_url="http://127.0.0.1:1", admin_token_env="FLEET_ABSENT_TOKEN"
    )
    row = fleet_ota.process_robot(robot, _options(tmp_path / "pkg.tar.gz"))
    assert row["result"] == "ERROR"
    assert "missing token env" in row["message"]


def test_process_robot_transport_error(tmp_path, monkeypatch):
    monkeypatch.setenv("FLEET_TOK", "tok")

    def boom(*args, **kwargs):
        raise urllib.error.URLError("connection refused")

    monkeypatch.setattr(fleet_ota, "_request", boom)
    robot = fleet_ota.Robot(name="r", base_url="http://127.0.0.1:1", admin_token_env="FLEET_TOK")
    row = fleet_ota.process_robot(robot, _options(tmp_path / "pkg.tar.gz"))
    assert row["result"] == "ERROR"
    assert "request error" in row["message"]


def test_process_robot_upload_oserror(tmp_path, monkeypatch):
    monkeypatch.setenv("FLEET_TOK", "tok")
    monkeypatch.setattr(fleet_ota, "_request", lambda *a, **k: (200, _status_bytes()))

    def boom(*args, **kwargs):
        raise OSError("disk full")

    monkeypatch.setattr(fleet_ota, "_upload", boom)
    robot = fleet_ota.Robot(name="r", base_url="http://127.0.0.1:1", admin_token_env="FLEET_TOK")
    row = fleet_ota.process_robot(robot, _options(tmp_path / "pkg.tar.gz"))
    assert row["result"] == "UPLOAD_FAILED"
    assert "upload error" in row["message"]


def test_process_robot_rollback_transport_error(tmp_path, monkeypatch):
    monkeypatch.setenv("FLEET_TOK", "tok")
    package = _write_package(tmp_path)

    def routed(base_url, token, method, path, verify_tls, timeout, data=None, headers=None):
        if path == "/api/ota/status":
            return 200, _status_bytes()
        if path == "/api/ota/upload":
            return 200, json.dumps({"package_id": "pkg-r"}).encode("utf-8")
        if path == "/api/ota/apply":
            return 500, b"{}"
        if path == "/api/ota/rollback":
            raise urllib.error.URLError("rollback endpoint down")
        raise AssertionError("unexpected path: %s" % path)

    monkeypatch.setattr(fleet_ota, "_request", routed)
    robot = fleet_ota.Robot(name="r", base_url="http://127.0.0.1:1", admin_token_env="FLEET_TOK")
    row = fleet_ota.process_robot(robot, _options(package))
    assert row["result"] == "ERROR"
    assert "rollback error" in row["message"]
