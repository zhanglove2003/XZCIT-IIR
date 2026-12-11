"""Negative + anti-false-positive tests for scripts/check_architecture.py.

Each rule must (a) pass on a clean skeleton and the real repository, and (b)
precisely flag an injected violation. No xfail/skip is allowed.
scripts/check_architecture.py 的负向与反误报测试。每条规则须（a）在干净骨架与真实仓库
通过，（b）精准拦截注入的违规。禁止 xfail/skip。
"""

from __future__ import annotations

import ast
import json
import runpy
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
SCRIPT = REPO / "scripts" / "check_architecture.py"
ENV_TABLE = '| 变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容 |\n| --- | --- | --- | --- | --- |\n'


# ---------------------------------------------------------------------------
# Fixtures / 夹具
# ---------------------------------------------------------------------------

def make_repo(tmp_path: Path) -> Path:
    """Create a minimal, fully clean repository skeleton under tmp_path.
    在 tmp_path 下创建可全绿的最小仓库骨架。"""
    def write(rel: str, content: str) -> None:
        p = tmp_path / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(content, encoding="utf-8", newline="\n")

    write("deploy/ENV_SCHEMA.md", ENV_TABLE + "| `OPI_WEB_PORT` | Web-Next | `8088` | 否 | 遗留 |\n")
    write(
        "deploy/systemd/iir.target",
        "[Unit]\nRequires=core.service\nWants=iir-chassis.service\nAfter=core.service\n",
    )
    write("deploy/systemd/iir-ota-agent.service", "[Unit]\nDescription=Independent OTA\n")
    write("Master/Web-Next/src/ros/.keep", "")
    write("Master/Web-Next/web/js/.keep", "")
    write("Master/iir_common/.keep", "")
    write("deploy/test/test_ok.py", "def test_ok():\n    assert True\n")
    return tmp_path


def inject(root: Path, rel: str, content: str) -> None:
    """Write (or overwrite) a file within the fixture root. 写入/覆盖夹具文件。"""
    p = root / rel
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(content, encoding="utf-8", newline="\n")


def run_gate(root: Path) -> subprocess.CompletedProcess:
    """Invoke the gate against root and capture output. 调用门禁并捕获输出。"""
    return subprocess.run(
        [sys.executable, str(SCRIPT), "--root", str(root)],
        capture_output=True, text=True, timeout=60,
    )


def _assert_hit(result: subprocess.CompletedProcess, rule: str) -> None:
    assert result.returncode == 1, f"expected exit 1\nstdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    assert f"[{rule}]" in result.stdout, f"expected {rule} hit\nstdout:\n{result.stdout}"


def _assert_clean(result: subprocess.CompletedProcess) -> None:
    assert result.returncode == 0, f"expected exit 0\nstdout:\n{result.stdout}\nstderr:\n{result.stderr}"


# ---------------------------------------------------------------------------
# Baseline: clean skeleton + real repo / 基线：干净骨架与真实仓库
# ---------------------------------------------------------------------------

def test_clean_skeleton_passes(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    result = run_gate(root)
    _assert_clean(result)
    assert "source=filesystem" in result.stdout


def test_real_repo_passes_zero_violations() -> None:
    result = subprocess.run(
        [sys.executable, str(SCRIPT), "--root", str(REPO), "--json"],
        capture_output=True, text=True, timeout=120,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    data = json.loads(result.stdout)
    assert data["violations"] == []
    assert data["exit_code"] == 0
    expected_source = "git" if (REPO / ".git").exists() else "filesystem"
    assert data["source"] == expected_source


def test_git_timeout_fails_the_gate_without_scanning_untracked_files(tmp_path, monkeypatch, capsys):
    root = make_repo(tmp_path)
    inject(root, 'Master/Web/untracked.py', 'x = 1\n')

    def time_out(args, **options):
        raise subprocess.TimeoutExpired(args, options['timeout'])

    main = runpy.run_path(str(SCRIPT))['main']
    monkeypatch.setattr(subprocess, 'run', time_out)
    status = main(['--root', str(root), '--json'])

    report = json.loads(capsys.readouterr().out)
    assert status == report['exit_code'] == 2
    assert report['source'] == 'git'
    assert report['violations'] == []
    assert report['errors'][0]['rule'] == 'R1'
    assert 'git ls-files timed out' in report['errors'][0]['message']


# ---------------------------------------------------------------------------
# R1 — retired subsystems / 退役体系
# ---------------------------------------------------------------------------

def test_r1_retired_dir_resurrected(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, "Master/Web/opi_robot/x.py", "x = 1\n")
    _assert_hit(run_gate(root), "R1")


@pytest.mark.parametrize("retired_path", [
    "Drivers/BSP/d50a_rs485/bsp_d50a.c",
    "Drivers/BSP/sos_button/bsp_sos.c",
    "Master/ROS/ros2_ws/src/iir_navigation/include/iir_navigation/vision_obstacle_layer.hpp",
    "Master/ROS/ros2_ws/src/iir_navigation/src/vision_obstacle_layer.cpp",
    "Master/ROS/ros2_ws/src/iir_navigation/test/vision_layer_probe.cpp",
])
def test_r1_retired_hardware_and_vision_paths_resurrected(
    tmp_path: Path, retired_path: str,
) -> None:
    root = make_repo(tmp_path)
    inject(root, retired_path, "x\n")
    result = run_gate(root)
    _assert_hit(result, "R1")
    assert f"[R1] {retired_path}: retired path resurrected" in result.stdout


def test_r1_retired_glob_service(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, "Master/Web-Next/deploy/c50c-web.service", "[Unit]\n")
    _assert_hit(run_gate(root), "R1")


def test_r1_retired_output_glob_subfile(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, "output/wp4-depth-static-20261128/probe.txt", "x\n")
    _assert_hit(run_gate(root), "R1")


def test_r1_untracked_cache_only_is_clean(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, "Master/Web/__pycache__/x.pyc", "x")
    _assert_clean(run_gate(root))


def test_r1_uses_filesystem_when_git_index_is_empty(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    subprocess.run(['git', 'init', '--quiet', str(root)], check=True)
    inject(root, 'Master/Web/resurrected.py', 'x = 1\n')
    result = run_gate(root)
    _assert_hit(result, 'R1')
    assert 'source=filesystem' in result.stdout


def test_r1_uses_git_index_when_files_are_tracked(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    subprocess.run(['git', 'init', '--quiet', str(root)], check=True)
    subprocess.run(['git', '-C', str(root), 'add', '.'], check=True)
    inject(root, 'Master/Web/local.py', 'x = 1\n')

    result = run_gate(root)
    _assert_clean(result)
    assert 'source=git' in result.stdout

    subprocess.run(['git', '-C', str(root), 'add', 'Master/Web/local.py'], check=True)
    _assert_hit(run_gate(root), 'R1')


@pytest.mark.parametrize('literal_pathspecs', ['0', '1'])
def test_r1_keeps_git_inventory_for_an_untracked_subtree(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, literal_pathspecs: str,
) -> None:
    monkeypatch.setenv('GIT_LITERAL_PATHSPECS', literal_pathspecs)
    subprocess.run(['git', 'init', '--quiet', str(tmp_path)], check=True)
    inject(tmp_path, 'tracked.txt', 'indexed outside the scan scope\n')
    subprocess.run(['git', '-C', str(tmp_path), 'add', 'tracked.txt'], check=True)
    subtree = tmp_path / 'nested'
    subtree.mkdir()
    root = make_repo(subtree)
    inject(root, 'Master/Web/local.py', 'x = 1\n')

    result = run_gate(root)
    _assert_clean(result)
    assert 'source=git' in result.stdout


# ---------------------------------------------------------------------------
# R2 — test hygiene / 测试卫生
# ---------------------------------------------------------------------------

def test_r2_non_test_file_in_deploy_test(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, "deploy/test/probe.py", "x = 1\n")
    _assert_hit(run_gate(root), "R2")


def test_r2_host_specific_path_in_test(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    host_marker = "/ho" + "me/"
    inject(root, "Master/Gateway/tests/test_x.py", "P = '" + host_marker + "runner/proj'\n")
    _assert_hit(run_gate(root), "R2")


def test_r2_deploy_path_and_tmp_path_are_clean(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, "Master/Gateway/tests/test_ok2.py", "P = '/opt/iir/current/x'\nQ = 'tmp_path'\n")
    _assert_clean(run_gate(root))


# ---------------------------------------------------------------------------
# R3 — logging discipline / 日志纪律
# ---------------------------------------------------------------------------

def test_r3_rust_raw_macro_in_production(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, "Master/Web-Next/src/main.rs", "fn main() {\n    eprintln!(\"x\");\n}\n")
    _assert_hit(run_gate(root), "R3")


@pytest.mark.parametrize('relative', [
    'Master/Gateway/app/app.py',
    'Master/BLE/app/scripts/provision.py',
    'Master/OTA/app/asr.py',
    'Master/iir_common/logging.py',
])
@pytest.mark.parametrize('code', ['print("d")\n', 'import builtins\nbuiltins.print("d")\n'])
def test_r3_python_raw_print_in_production(tmp_path: Path, relative: str, code: str) -> None:
    root = make_repo(tmp_path)
    inject(root, relative, code)
    _assert_hit(run_gate(root), "R3")


def test_r3_python_only_checks_calls_and_leaves_cli_stdout_available(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'Master/OTA/app/messages.py',
           '"""A docstring containing print(x)."""\n'
           'example = "print(x)"\n'
           '# comment\u2028print("still a comment")\n'
           'logger.debug(example)\n')
    inject(root, 'Master/iir_common/messages.py', 'separator = "one\u2028two"\n')
    inject(root, 'Master/ROS/ros2_ws/src/opi_robot/scripts/diagnose.py', 'print("ready")\n')
    inject(root, 'Master/ROS/ros2_ws/src/iir_interaction/iir_interaction/asr.py', 'print("event")\n')
    _assert_clean(run_gate(root))


def test_r3_comment_cfg_test_and_pprint_are_clean(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    rust = (
        "// avoid println! here\n"
        "#[cfg(test)]\n"
        "mod tests {\n"
        "    fn t() { println!(\"t\"); }\n"
        "}\n"
        "fn ok() { pprint(x); }\n"
    )
    inject(root, "Master/Web-Next/src/anti.rs", rust)
    _assert_clean(run_gate(root))


@pytest.mark.parametrize(('rust', 'line'), [
    ('// #[cfg(test)]\nmod live { fn run() { println!("live"); } }\n', 2),
    ('#[cfg(test)]\nfn setup() {}\nmod live { fn run() { println!("live"); } }\n', 3),
    ('#[cfg(test)]\nmod tests { fn t() { let _ = "{"; } }\nfn live() { println!("live"); }\n', 3),
    ('#[cfg(test)] mod tests {} fn live() { println!("live"); }\n', 1),
])
def test_r3_rust_test_module_exemption_stops_at_its_boundary(tmp_path: Path, rust: str, line: int) -> None:
    root = make_repo(tmp_path)
    filename = 'Master/Web-Next/src/example.rs'
    inject(root, filename, rust)
    result = run_gate(root)
    _assert_hit(result, 'R3')
    assert f'{filename}:{line}: raw eprintln!/println! in production' in result.stdout


def test_r3_rust_ignores_raw_strings_and_non_code_braces(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    rust = (
        'const DOC: &str = r##"A quote " then println!("sample")"##;\n'
        '# [ cfg ( test ) ]\n'
        'pub(crate)mod tests {\n'
        '    /* } */ const EXAMPLE: &str = r#"// }"#;\n'
        '    fn t() { let _ = \'\\u{7d}\'; println!("test"); }\n'
        '}\n'
    )
    inject(root, 'Master/Web-Next/src/example.rs', rust)
    _assert_clean(run_gate(root))


# ---------------------------------------------------------------------------
# R4 — module boundary + size ratchet / 模块边界与体量棘轮
# ---------------------------------------------------------------------------

@pytest.mark.parametrize(('module', 'statement'), [
    ('a', 'from Gateway.app import settings'),
    ('a', 'import os, OTA.app as ota'),
    ('a', 'from Master import (BLE as provisioning,)'),
    ('a', 'from Master.BLE.app import settings'),
    ('a', 'from ..Gateway.app import settings'),
    ('a', 'from .. import BLE'),
    ('nested/a', 'from ... import Gateway'),
    ('a', 'from app import settings'),
])
def test_r4_iir_common_reverse_dependency(tmp_path: Path, module: str, statement: str) -> None:
    root = make_repo(tmp_path)
    inject(root, f'Master/iir_common/{module}.py', statement + '\n')
    _assert_hit(run_gate(root), "R4")


def test_r4_iir_common_allows_shared_imports_and_example_text(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'Master/iir_common/nested/a.py',
           '"""Example from a service.\nfrom Gateway.app import settings\n"""\n'
           'from .. import auth\n'
           'from iir_common import auth\n'
           'from fastapi import HTTPException\n')
    _assert_clean(run_gate(root))


@pytest.mark.parametrize(('file', 'statement', 'service'), [
    ('Gateway/app/client.py', 'import OTA.app as ota', 'OTA'),
    ('OTA/app/client.py', 'from Master import Gateway', 'Gateway'),
    ('BLE/app/nested/client.py', 'from ....Gateway.app import settings', 'Gateway'),
    ('BLE/__init__.py', 'from .. import OTA', 'OTA'),
    ('Gateway/adapter.py', 'from OTA import app', 'OTA'),
    ('OTA/worker/adapter.py', 'import Gateway.app', 'Gateway'),
])
def test_r4_service_cannot_import_another_service(
    tmp_path: Path, file: str, statement: str, service: str,
) -> None:
    root = make_repo(tmp_path)
    inject(root, f'Master/{file}', '\n' + statement + '\n')
    result = run_gate(root)
    _assert_hit(result, 'R4')
    assert f'Master/{file}:2' in result.stdout
    assert f'cross-service dependency on {service}' in result.stdout


@pytest.mark.parametrize(('file', 'statement'), [
    ('Gateway/app/client.py', 'from app import settings'),
    ('OTA/app/client.py', 'from app.settings import Settings'),
    ('BLE/app/client.py', 'import logging, app.main as daemon'),
])
def test_r4_service_cannot_import_unqualified_app(
    tmp_path: Path, file: str, statement: str,
) -> None:
    root = make_repo(tmp_path)
    inject(root, f'Master/{file}', '\n' + statement + '\n')
    result = run_gate(root)
    _assert_hit(result, 'R4')
    assert f'Master/{file}:2' in result.stdout
    assert 'unqualified service import app' in result.stdout


def test_r4_service_allows_its_own_imports_and_shared_modules(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'Master/Gateway/app/client.py',
           'from . import settings\n'
           'from Gateway.app import settings\n'
           'from Master.Gateway.app import settings\n'
           'from Master import iir_common\n'
           'from ...iir_common import auth\n')
    inject(root, 'Master/Gateway/tests/test_services.py',
           'from OTA.app import settings\n'
           'from app import settings\n')
    _assert_clean(run_gate(root))


def test_r4_reports_static_import_cycle_with_files_and_lines(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'Master/OTA/app/config.py', '\nfrom OTA.app.nested import worker\n')
    inject(root, 'Master/OTA/app/nested/worker.py', 'from ..runner import run\n')
    inject(root, 'Master/OTA/app/runner.py', 'import Master.OTA.app.config as config\n')

    result = run_gate(root)
    _assert_hit(result, 'R4')
    assert 'static Python import cycle' in result.stdout
    for location in ['config.py:2', 'nested/worker.py:1', 'runner.py:1']:
        assert f'Master/OTA/app/{location}' in result.stdout


def test_r4_reports_cycle_through_explicit_package_import(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'Master/iir_common/__init__.py', 'from .auth import check\n')
    inject(root, 'Master/iir_common/auth.py', 'from iir_common import auth_mode\n')

    result = run_gate(root)
    _assert_hit(result, 'R4')
    assert 'static Python import cycle' in result.stdout
    assert 'Master/iir_common/__init__.py:1' in result.stdout
    assert 'Master/iir_common/auth.py:1' in result.stdout


def test_r4_reports_cycle_through_intermediate_package_initializer(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'Master/iir_common/__init__.py', '')
    inject(root, 'Master/iir_common/bootstrap.py',
           'from iir_common.plugins import worker\nDEFAULT = 1\n')
    inject(root, 'Master/iir_common/plugins/__init__.py', 'from ..bootstrap import DEFAULT\n')
    inject(root, 'Master/iir_common/plugins/worker.py', '')

    result = run_gate(root)
    _assert_hit(result, 'R4')
    assert 'static Python import cycle' in result.stdout
    assert 'Master/iir_common/bootstrap.py:1' in result.stdout
    assert 'Master/iir_common/plugins/__init__.py:1' in result.stdout


def test_r4_allows_acyclic_package_reexports_and_excludes_service_tests(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'Master/Gateway/app/__init__.py', 'from . import history\n')
    inject(root, 'Master/Gateway/app/history.py', 'from .models import CaptureRecord\n')
    inject(root, 'Master/Gateway/app/models.py', 'from iir_common import auth\n')
    inject(root, 'Master/iir_common/__init__.py', 'from .auth import verify\n')
    inject(root, 'Master/iir_common/auth.py', '"""Example: import Gateway.app.history."""\n')
    inject(root, 'Master/Gateway/tests/helpers.py', 'from . import fixtures\n')
    inject(root, 'Master/Gateway/tests/fixtures.py', 'from . import helpers\n')

    _assert_clean(run_gate(root))


def test_r4_iir_common_reports_syntax_errors(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'Master/iir_common/a.py', '\nfrom Gateway import (\n')
    result = run_gate(root)
    assert result.returncode == 2, result.stdout
    assert '[R3] ERROR: cannot parse Master/iir_common/a.py:2:' in result.stdout
    assert '[R4] ERROR: cannot parse Master/iir_common/a.py:2:' in result.stdout


@pytest.mark.parametrize('source', ['value = 1\n', 'from Gateway import (\n'])
def test_python_rules_parse_the_same_source_once(tmp_path: Path, monkeypatch, source: str) -> None:
    root = make_repo(tmp_path)
    rel = 'Master/iir_common/a.py'
    inject(root, rel, source)
    run_checks = runpy.run_path(str(SCRIPT))['run_checks']
    actual_parse = ast.parse
    inspected = []

    def record_parse(text, filename, *args, **kwargs):
        inspected.append(filename)
        return actual_parse(text, filename, *args, **kwargs)

    monkeypatch.setattr(ast, 'parse', record_parse)
    run_checks(root)

    assert inspected.count(rel) == 1


def test_r4_rust_module_over_size(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, "Master/Web-Next/src/ros/big.rs", "// filler\n" * 801)
    _assert_hit(run_gate(root), "R4")


def test_r4_js_module_over_size(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, "Master/Web-Next/web/js/big.js", "// filler\n" * 801)
    _assert_hit(run_gate(root), "R4")


def test_r4_prose_and_exempt_files_are_clean(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, "Master/iir_common/a.py", '"""Shared prose about the Gateway and OTA."""\nX = 1\n')
    inject(root, "Master/Web-Next/src/ros/tests.rs", "// filler\n" * 1200)
    inject(root, "Master/Web-Next/src/safety.rs", "// filler\n" * 900)
    _assert_clean(run_gate(root))


# ---------------------------------------------------------------------------
# R5 — env-var prefix anti-proliferation / 环境变量前缀防扩散
# ---------------------------------------------------------------------------

def test_r5_unregistered_env_var(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    name = "OPI_" + "NEW_FLAG"
    content = "import os\nV = os.environ.get(\"" + name + "\")\n"
    inject(root, "Master/Gateway/app/app.py", content)
    _assert_hit(run_gate(root), "R5")


def test_r5_registered_and_iir_are_clean(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    content = (
        '"""Doc mentions OPI_GATEWAY_* only, not an access."""\n'
        "import os\n"
        "A = os.environ.get(\"OPI_WEB_PORT\")\n"
        "B = os.environ.get(\"IIR_NEW\")\n"
    )
    inject(root, "Master/Gateway/app/app.py", content)
    _assert_clean(run_gate(root))


@pytest.mark.parametrize('access', [
    "os.environ[\n    'OPI_MISSING'\n]",
    "os.environ.get('OPI_' 'MISSING')",
    "os.environ.setdefault(\n    'OPI_MISSING', '1'\n)",
    "os.environ.pop(\n    'OPI_MISSING'\n)",
    "os.getenv(\n    'OPI_MISSING'\n)",
    "getenv('OPI_MISSING')",
])
def test_r5_reads_python_literal_env_accesses(tmp_path: Path, access: str) -> None:
    root = make_repo(tmp_path)
    inject(root, 'Master/Gateway/app/settings.py', 'value = ' + access + '\n')
    result = run_gate(root)
    _assert_hit(result, 'R5')
    assert 'unregistered OPI_MISSING env var' in result.stdout


def test_r5_ignores_python_comments_strings_and_unrelated_methods(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'Master/Gateway/app/settings.py',
           '# os.environ["OPI_COMMENT"]\n'
           'EXAMPLE = \'os.getenv("OPI_EXAMPLE")\'\n'
           'value = provider.getenv("OPI_METHOD")\n')
    _assert_clean(run_gate(root))


def test_r5_reports_unparseable_python_outside_service_scopes(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'deploy/helper.py', '\nvalue = os.getenv(\n')
    result = run_gate(root)
    assert result.returncode == 2, result.stdout
    assert '[R5] ERROR: cannot parse deploy/helper.py:2:' in result.stdout


def test_r5_reads_legacy_names_from_registry_rows(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'deploy/ENV_SCHEMA.md', ENV_TABLE +
           '| `WEB_TOOL_BIN` / `OPI_TOOL_FOLDER` | Test tool | Empty | No | Legacy |\n')
    inject(root, 'deploy/example.sh', 'echo "${WEB_TOOL_BIN}" "${OPI_TOOL_FOLDER}"\n')
    _assert_clean(run_gate(root))


@pytest.mark.parametrize('directive', [
    'Environment=OPI_FIRST=one WEB_SECOND=two',
    'Environment="OPI_FIRST=one" "WEB_SECOND=two words"',
    'Environment=OPI_FIRST=one \\\n    WEB_SECOND=two',
    'Environment = OPI_FIRST=one\\\n# comment between lines\nWEB_SECOND=two',
    r'''Environment='\x4fPI_FIRST=one' "\127EB_SECOND=two"''',
    r'Environment=\u004fPI_FIRST\x3done \U00000057EB_SECOND=two',
    r'Environment=OPI_FIRST=one WEB_SECOND=one\stwo "unterminated',
    r'Environment=OPI_FIRST=one WEB_SECOND=two IIR_BROKEN=\q OPI_IGNORED=three',
    r'Environment=OPI_FIRST=one WEB_SECOND=two IIR_BROKEN=\U00110000 OPI_IGNORED=three',
])
def test_r5_scans_all_systemd_environment_assignments(tmp_path: Path, directive: str) -> None:
    root = make_repo(tmp_path)
    inject(root, 'deploy/systemd/example.service', '[Service]\n' + directive + '\n')
    result = run_gate(root)
    _assert_hit(result, 'R5')
    assert 'OPI_FIRST' in result.stdout
    assert 'WEB_SECOND' in result.stdout
    assert 'OPI_IGNORED' not in result.stdout


def test_r5_does_not_parse_assignment_text_inside_systemd_value(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'deploy/systemd/example.service',
           '[Service]\nEnvironment="IIR_MESSAGE=text OPI_NOT_A_VARIABLE=value"\n')
    _assert_clean(run_gate(root))


@pytest.mark.parametrize('directive', [
    r'Environment=OPI_BAD=\x80 IIR_NEXT=ok',
    r'Environment=IIR_BAD=\x00 OPI_IGNORED=one',
    r'Environment=IIR_BAD=\400 OPI_IGNORED=one',
    r'Environment=IIR_BAD=\U00110000 OPI_IGNORED=one',
    r'Environment=IIR_MESSAGE=data\sOPI_HIDDEN=two',
])
def test_r5_matches_systemd_environment_escape_errors(tmp_path: Path, directive: str) -> None:
    root = make_repo(tmp_path)
    inject(root, 'deploy/systemd/example.service', '[Service]\n' + directive + '\n')
    _assert_clean(run_gate(root))


@pytest.mark.parametrize('invalid_value', [r'\x80', r'\ud800'])
def test_r5_continues_after_invalid_systemd_environment_value(tmp_path: Path, invalid_value: str) -> None:
    root = make_repo(tmp_path)
    inject(root, 'deploy/systemd/example.service', '[Service]\n'
           f'Environment=OPI_BAD={invalid_value} OPI_NEXT=ok\n'
           r'Environment=OPI_MULTIBYTE=\xc3\xa9' '\n')
    result = run_gate(root)
    _assert_hit(result, 'R5')
    assert 'OPI_BAD' not in result.stdout
    assert 'OPI_NEXT' in result.stdout
    assert 'OPI_MULTIBYTE' in result.stdout


def test_r5_only_reads_environment_in_the_service_section(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'deploy/systemd/example.service',
           '[Unit]\nEnvironment=OPI_IGNORED=one\n'
           '[Service]\nEnvironment=IIR_VALID=two\n'
           '[Install]\nEnvironment=WEB_IGNORED=three\n')
    _assert_clean(run_gate(root))


def test_r5_ignores_legacy_names_mentioned_in_prose(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'deploy/ENV_SCHEMA.md', ENV_TABLE +
           '| `OPI_OTHER` | `OPI_WEB_PORT` consumer | Empty | No | Legacy |\n'
           '\nSee `OPI_WEB_PORT` for an example.\n')
    inject(root, 'deploy/example.sh', 'echo "${OPI_WEB_PORT}"\n')
    _assert_hit(run_gate(root), 'R5')


@pytest.mark.parametrize('example', [
    '{row}',
    '````md\n{table}```\n````\n',
    '~~~markdown\n{table}~~~\n',
    '<!--\n{table}-->\n',
    '<pre>\n{table}</pre>\n',
    '<script type="text/plain">\n{table}</script>\n',
    '    ' + '\n    '.join(ENV_TABLE.splitlines()) + '\n    {row}',
])
def test_r5_ignores_examples_outside_registration_tables(tmp_path: Path, example: str) -> None:
    root = make_repo(tmp_path)
    row = '| `OPI_EXAMPLE` | Tool | Empty | No | Legacy |\n'
    doc = root / 'deploy/ENV_SCHEMA.md'
    inject(root, 'deploy/ENV_SCHEMA.md',
           doc.read_text(encoding='utf-8') + '\n' + example.format(row=row, table=ENV_TABLE + row))
    inject(root, 'deploy/example.sh', 'echo "${OPI_EXAMPLE}"\n')
    _assert_hit(run_gate(root), 'R5')


@pytest.mark.parametrize('schema', [None, '# Registry without entries\n'])
def test_r5_unavailable_registry_is_an_execution_error(tmp_path: Path, schema: str | None) -> None:
    root = make_repo(tmp_path)
    registry = root / 'deploy/ENV_SCHEMA.md'
    if schema is None:
        registry.unlink()
    else:
        inject(root, 'deploy/ENV_SCHEMA.md', schema)
    result = run_gate(root)
    assert result.returncode == 2, result.stdout
    assert '[R5] ERROR:' in result.stdout
    assert 'deploy/ENV_SCHEMA.md' in result.stdout


# ---------------------------------------------------------------------------
# R6 — independent-service boundary / 独立服务边界
# ---------------------------------------------------------------------------

def test_r6_requires_includes_ota_agent(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(
        root,
        "deploy/systemd/iir.target",
        "[Unit]\nRequires=core.service iir-ota-agent.service\nWants=iir-chassis.service\n",
    )
    _assert_hit(run_gate(root), "R6")


def test_r6_wants_missing_chassis(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(
        root,
        "deploy/systemd/iir.target",
        "[Unit]\nRequires=core.service\nWants=iir-pulse.service\n",
    )
    _assert_hit(run_gate(root), "R6")


@pytest.mark.parametrize(('file', 'unit', 'diagnostic'), [
    ('iir.target', 'Wants=iir-chassis.service iir-ota-agent.service', 'Wants='),
    ('iir.target', 'Wants=iir-chassis.service\nRequires=iir-chassis.service', 'Requires='),
    ('iir.target', 'Wants=iir-chassis.service\nBindsTo=iir-chassis.service', 'BindsTo='),
    ('iir.target', 'Wants=iir-chassis.service\nPropagatesStopTo=iir-ota-agent.service', 'PropagatesStopTo='),
    ('iir-ota-agent.service', 'PartOf = \\\n# continued below\n iir.target', 'PartOf='),
    ('iir-ota-agent.service', 'PartOf=default.target', 'PartOf='),
    ('iir-ota-agent.service', 'BindsTo=other.target iir.target\nBindsTo=', 'BindsTo='),
])
def test_r6_rejects_lifecycle_coupling(tmp_path: Path, file: str, unit: str, diagnostic: str) -> None:
    root = make_repo(tmp_path)
    inject(root, f'deploy/systemd/{file}', f'[Unit]\n{unit}\n')
    result = run_gate(root)
    _assert_hit(result, 'R6')
    assert f'deploy/systemd/{file}' in result.stdout
    assert diagnostic in result.stdout


def test_r6_reports_missing_ota_unit(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    (root / 'deploy/systemd/iir-ota-agent.service').unlink()
    result = run_gate(root)
    assert result.returncode == 2, result.stdout
    assert '[R6] ERROR: cannot read deploy/systemd/iir-ota-agent.service' in result.stdout


def test_r6_uses_unit_section_and_ordering_is_allowed(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'deploy/systemd/iir.target',
           '[Unit]\nWants=iir-chassis.service\nAfter=iir-ota-agent.service\n'
           '[Install]\nRequires=iir-ota-agent.service\n')
    inject(root, 'deploy/systemd/iir-ota-agent.service',
           '[Unit]\nAfter=iir.target\n[Service]\nPartOf=iir.target\n')
    _assert_clean(run_gate(root))


@pytest.mark.parametrize(('unit', 'directive'), [
    ('iir-ota-agent.service', 'WantedBy=iir.target'),
    ('iir-ota-agent.service', 'WantedBy="iir.target"'),
    ('iir-ota-agent.service', "RequiredBy=default.target 'iir.target'"),
    ('iir-ota-agent.service', 'WantedBy=iir.target "unterminated'),
    ('iir.target', 'RequiredBy="iir-ota-agent.service"'),
])
def test_r6_rejects_install_links_between_ota_and_target(tmp_path: Path, unit: str, directive: str) -> None:
    root = make_repo(tmp_path)
    path = root / 'deploy/systemd' / unit
    inject(root, f'deploy/systemd/{unit}',
           path.read_text(encoding='utf-8') + '\n[Install]\n' + directive + '\n')
    result = run_gate(root)
    _assert_hit(result, 'R6')
    assert f'deploy/systemd/{unit}' in result.stdout
    assert '[Install]' in result.stdout


def test_r6_install_reset_clears_only_its_own_directive(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    path = 'deploy/systemd/iir-ota-agent.service'
    content = ('[Service]\n[Install]\nWantedBy="iir.target"\nRequiredBy=iir.target\n'
               'WantedBy= \t\nWantedBy=default.target iir\\.target\n')
    inject(root, path, content)
    result = run_gate(root)
    _assert_hit(result, 'R6')
    assert '[Install] RequiredBy=' in result.stdout
    assert '[Install] WantedBy=' not in result.stdout

    inject(root, path, content + '\n[Install]\nRequiredBy=\n')
    _assert_clean(run_gate(root))


def test_r6_only_reads_lifecycle_directives_in_their_own_sections(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(root, 'deploy/systemd/iir-ota-agent.service',
           '[Unit]\nWantedBy=iir.target\n[Install]\nRequires=iir.target\nWantedBy=default.target\n')
    _assert_clean(run_gate(root))


def test_r6_comment_and_continuation_are_clean(tmp_path: Path) -> None:
    root = make_repo(tmp_path)
    inject(
        root,
        "deploy/systemd/iir.target",
        "[Unit]\n"
        "Requires=core.service\n"
        "Wants=iir-pulse.service\n"
        "Wants= \\\n"
        "  ; keep chassis weakly coupled \\\n"
        "    iir-chassis.service\n"
        "# iir-ota-agent.service stays independent of iir.target\n",
    )
    _assert_clean(run_gate(root))


# ---------------------------------------------------------------------------
# R7 — doc & plan anti-bloat gate / 文档与计划防膨胀门禁
# ---------------------------------------------------------------------------

def test_r7_blocks_plan_archive_and_handoff_paths(tmp_path):
    root = make_repo(tmp_path)
    inject(root, "docs/plans/next_sprint.md", "# Plan\n")
    inject(root, "docs/00_Global/SESSION_HANDOFF_20261211.md", "# Handoff\n")
    inject(root, "Master/Web-Next/docs/pr-shot.png", "fake")
    result = run_gate(root)
    _assert_hit(result, "R7")
    assert "docs/plans/next_sprint.md" in result.stdout
    assert "SESSION_HANDOFF_20261211.md" in result.stdout
    assert "Master/Web-Next/docs/pr-shot.png" in result.stdout


def test_r7_blocks_broken_relative_links_in_agents_md(tmp_path):
    root = make_repo(tmp_path)
    inject(root, "AGENTS.md", "# Router\nSee [missing](docs/does_not_exist.md).\n")
    result = run_gate(root)
    _assert_hit(result, "R7")
    assert "broken relative link: docs/does_not_exist.md" in result.stdout


def test_r7_passes_with_valid_agents_md_links(tmp_path):
    root = make_repo(tmp_path)
    inject(root, "AGENTS.md", "# Router\nSee [env](deploy/ENV_SCHEMA.md).\n")
    result = run_gate(root)
    assert result.returncode == 0, result.stdout
