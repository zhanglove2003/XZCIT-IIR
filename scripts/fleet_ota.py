#!/usr/bin/env python3
"""Fleet batch OTA tool driving the existing OTA HTTP agent.
车队批量 OTA 工具，驱动既有 OTA HTTP 服务。

Pure standard library only; no third-party dependencies.
仅使用 Python 标准库，不引入第三方依赖。
"""

import argparse
import concurrent.futures
import json
import os
import ssl
import sys
import time
import urllib.error
import urllib.request
import uuid
from dataclasses import dataclass

# Result enumeration is fixed by C-FLEET-CLI@1.
# 结果枚举由 C-FLEET-CLI@1 固定。
RESULT_SUCCESS = "SUCCESS"
RESULT_SKIPPED_GATE = "SKIPPED_GATE"
RESULT_UPLOAD_FAILED = "UPLOAD_FAILED"
RESULT_APPLY_FAILED = "APPLY_FAILED"
RESULT_ROLLED_BACK = "ROLLED_BACK"
RESULT_ERROR = "ERROR"

# Only LOCK-1/2/3 participate in the client-side online safety gate; LOCK-4/5 are
# enforced server-side during apply (D2 / C-OTA-HTTP@1).
# 仅 LOCK-1/2/3 参与客户端在线安全门控；LOCK-4/5 由服务端在 apply 时强制（D2）。
GATE_LOCK_IDS = ("LOCK-1", "LOCK-2", "LOCK-3")

SCOPE_CHOICES = ("all", "firmware", "master", "model")

# Defaults used when the manifest omits its "defaults" object.
# 清单缺少 "defaults" 时使用的默认值。
DEFAULT_TIMEOUT_S = 60.0
DEFAULT_POLL_INTERVAL_S = 2.0
DEFAULT_MAX_PARALLEL = 4
DEFAULT_SCOPE = "all"


class ManifestError(Exception):
    """Raised when the fleet manifest or CLI values are invalid (exit code 2).
    车队清单或命令行取值非法时抛出（退出码 2）。
    """


@dataclass(frozen=True)
class Robot:
    name: str
    base_url: str
    admin_token_env: str
    verify_tls: bool = True


@dataclass(frozen=True)
class Options:
    package: str
    scope: str
    timeout_s: float
    poll_interval_s: float
    max_parallel: int
    insecure: bool


def load_manifest(path):
    """Load and validate the fleet manifest, returning robots/defaults/package.
    加载并校验车队清单，返回 robots/defaults/package。
    """
    try:
        with open(path, "r", encoding="utf-8") as handle:
            raw = json.load(handle)
    except FileNotFoundError:
        raise ManifestError("manifest not found: %s" % path)
    except (OSError, ValueError) as exc:
        raise ManifestError("cannot read manifest %s: %s" % (path, exc))

    if not isinstance(raw, dict):
        raise ManifestError("manifest root must be a JSON object")
    if raw.get("schema_version") != 1:
        raise ManifestError("unsupported schema_version (expected 1)")

    package = raw.get("package")
    if not isinstance(package, str) or not package:
        raise ManifestError("package must be a non-empty string")

    defaults = raw.get("defaults", {})
    if defaults is None:
        defaults = {}
    if not isinstance(defaults, dict):
        raise ManifestError("defaults must be a JSON object")

    robots_raw = raw.get("robots")
    if not isinstance(robots_raw, list) or not robots_raw:
        raise ManifestError("robots must be a non-empty list")

    robots = []
    seen = set()
    for entry in robots_raw:
        if not isinstance(entry, dict):
            raise ManifestError("each robot entry must be a JSON object")
        name = entry.get("name")
        base_url = entry.get("base_url")
        token_env = entry.get("admin_token_env")
        if not isinstance(name, str) or not name:
            raise ManifestError("robot.name is required")
        if name in seen:
            raise ManifestError("duplicate robot name: %s" % name)
        seen.add(name)
        if not isinstance(base_url, str) or not _is_http_url(base_url):
            raise ManifestError("robot %s has invalid base_url" % name)
        if not isinstance(token_env, str) or not token_env:
            raise ManifestError("robot %s admin_token_env is required" % name)
        verify_tls = entry.get("verify_tls", True)
        if not isinstance(verify_tls, bool):
            raise ManifestError("robot %s verify_tls must be boolean" % name)
        robots.append(
            Robot(
                name=name,
                base_url=base_url,
                admin_token_env=token_env,
                verify_tls=verify_tls,
            )
        )
    return robots, defaults, package


def _is_http_url(value):
    return value.startswith("http://") or value.startswith("https://")


def build_options(defaults, manifest_package, args):
    """Merge CLI flags over manifest defaults into a resolved Options value.
    将命令行参数覆盖到清单默认值之上，得到最终 Options。
    """
    package = args.package if args.package else manifest_package
    scope = args.scope if args.scope else defaults.get("scope", DEFAULT_SCOPE)
    timeout_s = args.timeout if args.timeout is not None else defaults.get("timeout_s", DEFAULT_TIMEOUT_S)
    poll_interval = (
        args.poll_interval if args.poll_interval is not None else defaults.get("poll_interval_s", DEFAULT_POLL_INTERVAL_S)
    )
    max_parallel = (
        args.max_parallel if args.max_parallel is not None else defaults.get("max_parallel", DEFAULT_MAX_PARALLEL)
    )

    if scope not in SCOPE_CHOICES:
        raise ManifestError("invalid scope: %s" % scope)
    try:
        timeout_s = float(timeout_s)
        poll_interval = float(poll_interval)
        max_parallel = int(max_parallel)
    except (TypeError, ValueError):
        raise ManifestError("timeout/poll_interval/max_parallel must be numeric")
    if max_parallel < 1:
        raise ManifestError("max_parallel must be >= 1")
    if timeout_s <= 0:
        raise ManifestError("timeout must be > 0")
    if poll_interval < 0:
        raise ManifestError("poll_interval must be >= 0")

    return Options(
        package=package,
        scope=scope,
        timeout_s=timeout_s,
        poll_interval_s=poll_interval,
        max_parallel=max_parallel,
        insecure=bool(args.insecure),
    )


def _ssl_context(verify_tls):
    context = ssl.create_default_context()
    if not verify_tls:
        context.check_hostname = False
        context.verify_mode = ssl.CERT_NONE
    return context


def _request(base_url, token, method, path, verify_tls, timeout, data=None, headers=None):
    """Perform one HTTP request, returning (status_code, body_bytes).
    执行一次 HTTP 请求，返回 (状态码, 响应体字节)。

    HTTPError is folded into a normal (code, body) tuple so callers can treat
    every non-2xx uniformly; transport-level failures propagate as exceptions.
    将 HTTPError 折叠为普通 (code, body)，供调用方统一按非 2xx 处理；传输层
    失败以异常向上抛出。
    """
    url = base_url.rstrip("/") + path
    request = urllib.request.Request(url, data=data, method=method)
    request.add_header("Authorization", "Bearer %s" % token)
    for key, value in (headers or {}).items():
        request.add_header(key, value)
    context = _ssl_context(verify_tls)
    try:
        with urllib.request.urlopen(request, timeout=timeout, context=context) as response:
            return response.getcode(), response.read()
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read()


def _decode_json(body):
    try:
        return json.loads(body.decode("utf-8"))
    except (ValueError, UnicodeDecodeError):
        return None


def _gate(body):
    """Evaluate the online safety gate from a status payload.
    依据状态响应判断在线安全门控。
    """
    payload = _decode_json(body)
    if not isinstance(payload, dict):
        return False, "invalid status json"
    if payload.get("busy") is not False:
        return False, "agent busy"
    interlocks = payload.get("interlocks")
    if not isinstance(interlocks, list):
        return False, "invalid interlocks"
    passed = {}
    for item in interlocks:
        if not isinstance(item, dict):
            continue
        lock_id = item.get("lock_id")
        if isinstance(lock_id, str):
            passed[lock_id] = item.get("passed")
    for lock_id in GATE_LOCK_IDS:
        if passed.get(lock_id) is not True:
            return False, "%s not passed" % lock_id
    return True, "ok"


def _upload(base_url, token, package_path, verify_tls, timeout):
    """Upload the package as multipart/form-data under the "file" field.
    以 multipart/form-data 的 "file" 字段上传升级包。
    """
    boundary = "----iirfleet" + uuid.uuid4().hex
    filename = os.path.basename(package_path)
    with open(package_path, "rb") as handle:
        content = handle.read()
    head = (
        "--%s\r\n" % boundary
        + 'Content-Disposition: form-data; name="file"; filename="%s"\r\n' % filename
        + "Content-Type: application/gzip\r\n\r\n"
    ).encode("utf-8")
    tail = ("\r\n--%s--\r\n" % boundary).encode("utf-8")
    body = head + content + tail
    headers = {"Content-Type": "multipart/form-data; boundary=%s" % boundary}
    return _request(base_url, token, "POST", "/api/ota/upload", verify_tls, timeout, data=body, headers=headers)


def _apply(base_url, token, scope, package_id, verify_tls, timeout):
    payload = json.dumps({"scope": scope, "package_id": package_id}).encode("utf-8")
    headers = {"Content-Type": "application/json"}
    return _request(base_url, token, "POST", "/api/ota/apply", verify_tls, timeout, data=payload, headers=headers)


def _rollback_row(base_url, token, verify_tls, timeout, apply_code):
    """Roll back after an apply failure and classify the outcome.
    在 apply 失败后回滚并归类结果。
    """
    try:
        code, _ = _request(base_url, token, "POST", "/api/ota/rollback", verify_tls, timeout, data=b"")
    except (urllib.error.URLError, OSError, ssl.SSLError) as exc:
        return RESULT_ERROR, "apply failed (HTTP %s); rollback error: %s" % (apply_code, exc)
    if code == 200:
        return RESULT_ROLLED_BACK, "apply failed (HTTP %s); rolled back" % apply_code
    return RESULT_ERROR, "apply failed (HTTP %s); rollback HTTP %s" % (apply_code, code)


def _poll_until_idle(base_url, token, verify_tls, timeout, interval):
    """Poll status until busy==false or the timeout budget is exhausted.
    轮询状态直到 busy==false 或耗尽超时预算。

    Returns an optional message suffix; an empty string means the agent went idle
    before the timeout. Per D3 the apply result itself was already decided by the
    apply job status, so a poll timeout does not downgrade SUCCESS.
    返回可选的附加说明；空串表示在超时前已空闲。按 D3，apply 结果已由 job 状态
    决定，因此轮询超时不改变 SUCCESS 判定。
    """
    deadline = time.monotonic() + timeout
    while True:
        try:
            code, body = _request(base_url, token, "GET", "/api/ota/status", verify_tls, timeout)
        except (urllib.error.URLError, OSError, ssl.SSLError):
            code, body = 0, b""
        if code == 200:
            payload = _decode_json(body)
            if isinstance(payload, dict) and payload.get("busy") is False:
                return ""
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return "; poll timeout"
        time.sleep(max(0.05, min(interval, remaining)))


def process_robot(robot, options):
    """Run the full per-robot pipeline and return a result row.
    执行单车的完整流程并返回结果行。
    """
    row = {"robot": robot.name, "result": RESULT_ERROR, "package_id": "", "message": ""}

    token = os.environ.get(robot.admin_token_env)
    if not token:
        row["message"] = "missing token env: %s" % robot.admin_token_env
        return row

    verify_tls = robot.verify_tls and not options.insecure
    base_url = robot.base_url
    timeout = options.timeout_s

    try:
        code, body = _request(base_url, token, "GET", "/api/ota/status", verify_tls, timeout)
        if code != 200:
            row["result"] = RESULT_SKIPPED_GATE
            row["message"] = "status HTTP %s" % code
            return row
        gate_ok, reason = _gate(body)
        if not gate_ok:
            row["result"] = RESULT_SKIPPED_GATE
            row["message"] = "gate blocked: %s" % reason
            return row

        try:
            code, body = _upload(base_url, token, options.package, verify_tls, timeout)
        except OSError as exc:
            row["result"] = RESULT_UPLOAD_FAILED
            row["message"] = "upload error: %s" % exc
            return row
        package_id = ""
        if code == 200:
            payload = _decode_json(body)
            if isinstance(payload, dict):
                package_id = payload.get("package_id") or ""
        if not package_id:
            row["result"] = RESULT_UPLOAD_FAILED
            row["message"] = "upload HTTP %s" % code
            return row
        row["package_id"] = package_id

        code, body = _apply(base_url, token, options.scope, package_id, verify_tls, timeout)
        applied = code == 200
        if applied:
            payload = _decode_json(body)
            applied = isinstance(payload, dict) and payload.get("status") == "SUCCESS"
        if not applied:
            row["result"], row["message"] = _rollback_row(base_url, token, verify_tls, timeout, code)
            return row

        suffix = _poll_until_idle(base_url, token, verify_tls, timeout, options.poll_interval_s)
        row["result"] = RESULT_SUCCESS
        row["message"] = "applied" + suffix
        return row
    except (urllib.error.URLError, OSError, ssl.SSLError) as exc:
        row["result"] = RESULT_ERROR
        row["message"] = "request error: %s" % exc
        return row


def _run_parallel(robots, options):
    if not robots:
        return []
    with concurrent.futures.ThreadPoolExecutor(max_workers=options.max_parallel) as pool:
        return list(pool.map(lambda robot: process_robot(robot, options), robots))


def run_fleet(robots, options, canary_name):
    """Execute the fleet, returning (rows, aborted_flag).
    执行车队升级，返回 (结果行, 是否中止)。
    """
    if not canary_name:
        return _run_parallel(robots, options), False
    canary = next(robot for robot in robots if robot.name == canary_name)
    first = process_robot(canary, options)
    if first["result"] != RESULT_SUCCESS:
        return [first], True
    others = [robot for robot in robots if robot.name != canary_name]
    return [first] + _run_parallel(others, options), False


def _exit_code(rows, aborted):
    if aborted:
        return 1
    failures = {RESULT_UPLOAD_FAILED, RESULT_APPLY_FAILED, RESULT_ROLLED_BACK, RESULT_ERROR}
    if any(row["result"] in failures for row in rows):
        return 1
    return 0


def _render_results(rows, as_json):
    records = [
        {
            "robot": row["robot"],
            "result": row["result"],
            "package_id": row["package_id"],
            "message": row["message"],
        }
        for row in rows
    ]
    if as_json:
        print(json.dumps(records, ensure_ascii=False, indent=2))
        return
    print(_format_table(records))


def _format_table(records):
    headers = ("robot", "result", "package_id", "message")
    widths = [len(header) for header in headers]
    for record in records:
        for index, key in enumerate(headers):
            widths[index] = max(widths[index], len(str(record[key])))

    def render_line(values):
        return " | ".join(str(value).ljust(widths[index]) for index, value in enumerate(values))

    lines = [render_line(headers), "-+-".join("-" * width for width in widths)]
    for record in records:
        lines.append(render_line([record[key] for key in headers]))
    return "\n".join(lines)


def _render_plan(robots, options, canary_name, as_json):
    plan = {
        "dry_run": True,
        "canary": canary_name,
        "scope": options.scope,
        "package": options.package,
        "max_parallel": options.max_parallel,
        "timeout_s": options.timeout_s,
        "poll_interval_s": options.poll_interval_s,
        "robots": [robot.name for robot in robots],
    }
    if as_json:
        print(json.dumps(plan, ensure_ascii=False, indent=2))
        return
    print("DRY-RUN plan (no requests sent)")
    print("  canary: %s" % (canary_name or "<none>"))
    print("  scope: %s" % options.scope)
    print("  package: %s" % options.package)
    print("  max_parallel: %s" % options.max_parallel)
    print("  timeout_s: %s" % options.timeout_s)
    print("  poll_interval_s: %s" % options.poll_interval_s)
    print("  robots: %s" % ", ".join(plan["robots"]))


def _build_parser():
    parser = argparse.ArgumentParser(prog="fleet_ota.py", description="Fleet batch OTA tool")
    parser.add_argument("--fleet", required=True, metavar="FILE", help="fleet manifest JSON file")
    canary_group = parser.add_mutually_exclusive_group()
    canary_group.add_argument("--canary", metavar="NAME", default=None, help="run this robot first; abort on failure")
    canary_group.add_argument("--no-canary", action="store_true", help="push all robots concurrently")
    parser.add_argument("--package", metavar="PATH", default=None, help="override manifest package path")
    parser.add_argument("--scope", choices=SCOPE_CHOICES, default=None, help="apply scope")
    parser.add_argument("--timeout", type=float, default=None, metavar="S", help="per-robot timeout seconds")
    parser.add_argument("--poll-interval", type=float, default=None, metavar="S", help="status poll interval seconds")
    parser.add_argument("--max-parallel", type=int, default=None, metavar="N", help="max concurrent robots")
    parser.add_argument("--json", action="store_true", help="emit results as a JSON array")
    parser.add_argument("--dry-run", action="store_true", help="parse and print the plan only")
    parser.add_argument("--insecure", action="store_true", help="disable TLS verification for all robots")
    return parser


def main(argv=None):
    args = _build_parser().parse_args(argv)
    try:
        robots, defaults, package = load_manifest(args.fleet)
        options = build_options(defaults, package, args)
        canary_name = args.canary
        if canary_name and canary_name not in {robot.name for robot in robots}:
            raise ManifestError("unknown canary robot: %s" % canary_name)
    except ManifestError as exc:
        print("error: %s" % exc, file=sys.stderr)
        return 2

    if args.dry_run:
        _render_plan(robots, options, canary_name, args.json)
        return 0

    rows, aborted = run_fleet(robots, options, canary_name)
    _render_results(rows, args.json)
    return _exit_code(rows, aborted)


if __name__ == "__main__":
    sys.exit(main())
