#!/usr/bin/env python3
"""Machine-enforced architecture gate for the XZCIT-IIR repository.

Read-only static checks (R1-R6) that fail fast when architectural drift re-appears.
Pure standard library, no network, never executes inspected code, fast (< 5s).

XZCIT-IIR 仓库的机器强制架构门禁。只读静态检查（R1-R6），在架构漂移回归时快速失败。
仅用标准库、不联网、不执行被检代码、执行快（< 5s）。

Rules / 规则:
  R1  Retired subsystems must not be resurrected (retired paths/globs).
  R2  Test hygiene: deploy/test only test files; no host-specific paths in tests.
  R3  Logging discipline: no raw eprintln!/println! in Web-Next Rust production
      (excluding #[cfg(test)] and logging.rs); no direct print or builtins.print
      calls in Gateway, OTA, BLE, ROS packages or iir_common. The opi_robot CLI
      scripts and the interaction ASR adapter keep their output contracts.
  R4  Module boundary + size ratchet: production Python services are independent;
      iir_common must not import Gateway/OTA/BLE; no unqualified app imports;
      explicit static imports among these Python modules must be acyclic;
      ros/*.rs (not tests.rs) and web/js/*.js must be <= 800 lines.
  R5  Env-var prefix anti-proliferation: new OPI_*/WEB_* env accesses must be
      registry-approved (deploy/ENV_SCHEMA.md); new names use IIR_*.
  R6  Independent-service boundary: no direct lifecycle coupling between
      iir.target and OTA in [Unit] or [Install]; iir.target pulls in the chassis via Wants=.

R1 uses a populated Git index as the inventory, excluding untracked leftovers.
With an empty index or unavailable Git, the gate walks the filesystem and
skips cache/build dirs.
R1 使用已有内容的 Git 索引作为清单，排除未跟踪残留。索引为空或 Git 不可用时，
门禁遍历文件树并跳过缓存和构建目录。

This script intentionally does NOT import/reuse scripts/check_encoding.py; the
two tools differ in authority source, exit-code semantics and rule registry.
本脚本刻意不复用 scripts/check_encoding.py：两者在权威源、退出码语义与规则注册上
不兼容。
"""

from __future__ import annotations

import argparse
import ast
import fnmatch
import json
import os
import re
import shlex
import subprocess
import sys
import tokenize
from collections.abc import Iterator
from dataclasses import dataclass, field
from graphlib import CycleError, TopologicalSorter
from io import StringIO
from pathlib import Path

# ---------------------------------------------------------------------------
# Policy constants / 策略常量
# ---------------------------------------------------------------------------

# R1: retired subsystems. Each entry is (kind, value); kind is "dir" (prefix) or
# "glob" (fnmatch on the full POSIX path).
# R1：已退役体系。每项为 (kind, value)，kind 为 "dir"（前缀）或 "glob"（全路径通配）。
RETIRED_PATHS: tuple[tuple[str, str], ...] = (
    ("dir", "Master/Web"),
    ("dir", "Master/ROS/systemd"),
    ("dir", "Master/ROS/ros2_ws/src/iir_navigation_vision"),
    ("dir", "Master/ROS/ros2_ws/src/opi_robot/opi_robot/web_node"),
    ("glob", "Master/Web-Next/deploy/c50c-*.service"),
    ("glob", "output/wp4-depth-static-*"),
    ("dir", "Drivers/BSP/d50a_rs485"),
)

# Directories skipped by the filesystem fallback and by per-rule scans.
# 文件树回退与各规则扫描跳过的目录。
SKIP_DIRS: frozenset[str] = frozenset({
    ".git", "__pycache__", "build", "install", "log", "target",
    "node_modules", ".pytest_cache", ".codeartsdoer",
})

# R4 size ratchet thresholds.
# R4 体量棘轮阈值。
ROS_RS_MAX_LINES = 800
WEB_JS_MAX_LINES = 800
GIT_INVENTORY_TIMEOUT_SECONDS = 60

# R2 host-specific markers forbidden in test files.
# R2 测试文件中禁止的宿主机硬编码路径标记。
HOST_PATH_MARKERS: tuple[str, ...] = ("/home/", "robot-task-worktrees")

# R3 production Python paths and the interaction ASR stdout adapter.
# R3 Python 生产路径与依赖标准输出的 ASR 适配器。
PYTHON_LOG_SCOPES = (
    "Master/Gateway/app/", "Master/OTA/app/", "Master/BLE/app/",
    "Master/iir_common/", "Master/ROS/ros2_ws/src/",
)
ROS_CLI_SCRIPTS = "Master/ROS/ros2_ws/src/opi_robot/scripts/"
ASR_STDOUT_ADAPTER = "Master/ROS/ros2_ws/src/iir_interaction/iir_interaction/asr.py"

# R3 logging.rs is exempt for Rust.
# R3 中 Rust 的 logging.rs 豁免。
RUST_LOG_FILE = "logging.rs"

# R6 systemd units.
# R6 systemd 单元。
OTA_AGENT_UNIT = "iir-ota-agent.service"
CHASSIS_UNIT = "iir-chassis.service"
IIR_TARGET = "iir.target"
SYSTEMD_DIR = "deploy/systemd"
UNIT_LIFECYCLE_DIRECTIVES = (
    "Requires", "Wants", "Requisite", "BindsTo", "PartOf", "Upholds",
    "Conflicts", "PropagatesStopTo", "StopPropagatedFrom",
    "RequiresOverridable", "RequisiteOverridable",
)
INSTALL_LIFECYCLE_DIRECTIVES = ("WantedBy", "RequiredBy")

# ---------------------------------------------------------------------------
# Data model / 数据模型
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Violation:
    """A single gate violation. 单条门禁违规。"""

    rule: str
    path: str
    line: int | None
    message: str


@dataclass
class RuleError:
    """A rule could not run (e.g. missing file); maps to exit code 2. 规则无法执行。"""

    rule: str
    message: str


@dataclass
class RuleResult:
    """Aggregated result for one rule. 单条规则的聚合结果。"""

    rule: str
    title: str
    checked: int = 0
    violations: list[Violation] = field(default_factory=list)
    errors: list[RuleError] = field(default_factory=list)


@dataclass
class ScanContext:
    """Inputs shared by all rule functions. 各规则函数共享的输入。"""

    root: Path
    source: str
    files: list[str]
    text_cache: dict[str, str | None] = field(default_factory=dict)
    _python_cache: dict[str, ast.Module | str] = field(default_factory=dict)

    def read_text(self, rel: str) -> str | None:
        if rel not in self.text_cache:
            try:
                self.text_cache[rel] = (self.root / rel).read_text(encoding="utf-8")
            except (OSError, UnicodeDecodeError):
                self.text_cache[rel] = None
        return self.text_cache[rel]

    def read_lines(self, rel: str) -> list[str] | None:
        text = self.read_text(rel)
        return None if text is None else text.splitlines()

    def parse_python(self, rel: str, result: RuleResult) -> ast.Module | None:
        """Share the parsed source while reporting failures for each consuming rule."""
        if rel not in self._python_cache:
            # Preserve Python's source line boundaries in AST diagnostics.
            text = self.read_text(rel)
            if text is None:
                self._python_cache[rel] = f"cannot read {rel}"
            else:
                try:
                    self._python_cache[rel] = ast.parse(text, filename=rel)
                except SyntaxError as exc:
                    self._python_cache[rel] = f"cannot parse {rel}:{exc.lineno}: {exc.msg}"
        parsed = self._python_cache[rel]
        if isinstance(parsed, str):
            result.errors.append(RuleError(result.rule, parsed))
            return None
        return parsed


# ---------------------------------------------------------------------------
# Infrastructure: inventory + noise stripping / 基础设施：清单与噪声剥离
# ---------------------------------------------------------------------------

def _is_skipped(rel_posix: str) -> bool:
    return any(part in SKIP_DIRS for part in rel_posix.split("/"))


def resolve_inventory(root: Path) -> tuple[str, list[str]]:
    """Return (source, sorted POSIX-relative file list).

    Uses a populated Git index or walks the filesystem skipping cache/build dirs.
    Returns ("git"|"filesystem", files).
    使用已有内容的 Git 索引或遍历文件树（跳过缓存和构建目录）。返回来源及文件清单。
    """
    try:
        # Match the whole index even when root is a subdirectory. Git reports
        # paths relative to root, including ../ for tracked entries outside it.
        listing = subprocess.run(
            ["git", "--no-literal-pathspecs", "-C", str(root), "ls-files", "-z", "--", ":/"],
            capture_output=True, timeout=GIT_INVENTORY_TIMEOUT_SECONDS,
        )
    except OSError:
        listing = None
    if listing is not None and listing.returncode == 0 and listing.stdout:
        indexed_paths = listing.stdout.decode("utf-8").split("\x00")
        files = {
            rel for rel in indexed_paths
            if rel and not rel.startswith("../") and not _is_skipped(rel)
        }
        return "git", sorted(files)

    files = []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
        for name in filenames:
            if name.endswith(".pyc"):
                continue
            full = Path(dirpath) / name
            rel = os.path.relpath(full.as_posix(), root.as_posix()).replace(os.sep, "/")
            if _is_skipped(rel):
                continue
            files.append(rel)
    return "filesystem", sorted(set(files))


def strip_rust(lines: list[str]) -> tuple[list[str], list[tuple[int, int]]]:
    """Return (code_lines, cfg_test_ranges) for a Rust source.

    Single-pass character state machine removes //, /* */ comments and string
    literals (replacing with spaces, preserving columns), and records the line
    ranges covered by `#[cfg(test)]` (both `mod x;` and `mod x { ... }` forms).
    返回 (code_lines, cfg_test_ranges)。单遍字符状态机移除 //、/* */ 注释与字符串
    字面量（替换为空格、保持列宽），并记录 `#[cfg(test)]` 覆盖的行区间（`mod x;`
    与 `mod x { ... }` 两种形式）。
    """
    text = "\n".join(lines)
    n = len(text)
    out = list(text)
    cfg_ranges: list[tuple[int, int]] = []
    i = 0
    state = "code"  # code | line_comment | block_comment | str | char
    block_depth = 0
    while i < n:
        ch = text[i]
        nxt = text[i + 1] if i + 1 < n else ""
        if state == "code":
            if ch == "/" and nxt == "/":
                state = "line_comment"
                out[i] = out[i + 1] = " "
                i += 2
                continue
            if ch == "/" and nxt == "*":
                state = "block_comment"
                block_depth = 1
                out[i] = out[i + 1] = " "
                i += 2
                continue
            if ch == '"':
                state = "str"
                out[i] = " "
                i += 1
                continue
            if ch == "'":
                # Treat as char literal only for simple 'x' / '\n' forms; else apostrophe.
                m = re.match(r"'(?:\\.|[^\\'])'", text[i:])
                if m:
                    for k in range(i, i + m.end()):
                        out[k] = " "
                    i += m.end()
                    continue
                i += 1
                continue
            i += 1
            continue
        if state == "line_comment":
            if ch == "\n":
                state = "code"
            else:
                out[i] = " "
            i += 1
            continue
        if state == "block_comment":
            if ch == "/" and nxt == "*":
                block_depth += 1
                out[i] = out[i + 1] = " "
                i += 2
                continue
            if ch == "*" and nxt == "/":
                block_depth -= 1
                out[i] = out[i + 1] = " "
                i += 2
                if block_depth == 0:
                    state = "code"
                continue
            if ch != "\n":
                out[i] = " "
            i += 1
            continue
        if state == "str":
            if ch == "\\":
                if i + 1 < n and text[i + 1] != "\n":
                    out[i] = out[i + 1] = " "
                i += 2
                continue
            if ch == '"':
                out[i] = " "
                state = "code"
                i += 1
                continue
            if ch != "\n":
                out[i] = " "
            i += 1
            continue
    code_lines = "".join(out).split("\n")

    # cfg(test) ranges: find '#[cfg(test)]' then the following mod item body.
    # cfg(test) 区间：定位 '#[cfg(test)]' 之后 mod 项的体范围。
    for idx, line in enumerate(lines):
        if "#[cfg(test)]" not in line:
            continue
        # Look from this line onward for 'mod' + '{' (block) or ';' (semicolon form).
        j = idx
        brace_seen = False
        depth = 0
        start_line = idx
        while j < len(lines):
            seg = strip_rust_single_line(lines[j])
            if not brace_seen and re.search(r"\bmod\b", seg):
                if "{" in seg:
                    brace_seen = True
                    depth += seg.count("{") - seg.count("}")
                    if depth <= 0:
                        cfg_ranges.append((start_line, j))
                        break
                elif ";" in seg:
                    cfg_ranges.append((start_line, j))
                    break
            elif brace_seen:
                depth += seg.count("{") - seg.count("}")
                if depth <= 0:
                    cfg_ranges.append((start_line, j))
                    break
            j += 1
        else:
            cfg_ranges.append((start_line, len(lines) - 1))
    return code_lines, cfg_ranges


def strip_rust_single_line(line: str) -> str:
    """Remove // comments from a single line for keyword scanning. 单行去 // 注释。"""
    idx = line.find("//")
    return line if idx < 0 else line[:idx]


def _in_ranges(lineno: int, ranges: list[tuple[int, int]]) -> bool:
    # ranges are 0-based inclusive indices; lineno is 0-based.
    return any(lo <= lineno <= hi for lo, hi in ranges)


def _systemd_directives(lines: list[str]) -> Iterator[tuple[str, str, str]]:
    """Yield (section, key, raw value) after joining systemd logical lines."""
    section = ""
    continuation = ""
    for raw in [*lines, ""]:
        if raw.lstrip().startswith(("#", ";")):
            continue
        line = continuation + raw
        trailing_backslashes = len(line) - len(line.rstrip("\\"))
        if trailing_backslashes % 2:
            continuation = line[:-1] + " "
            continue
        continuation = ""
        line = line.strip()
        if line.startswith("[") and line.endswith("]"):
            section = line[1:-1]
        elif section:
            key, separator, value = line.partition("=")
            if separator:
                yield section, key.strip(), value.strip()


def _systemd_install_words(value: str) -> Iterator[str]:
    """Read [Install] list words with quotes removed and backslashes retained."""
    lexer = shlex.shlex(value, posix=True)
    lexer.whitespace_split = True
    lexer.commenters = ""
    lexer.escape = ""
    try:
        yield from lexer
    except ValueError:
        # systemd keeps words already consumed before an unterminated quote.
        return


# ---------------------------------------------------------------------------
# Rules / 规则
# ---------------------------------------------------------------------------

def rule_r1_retired(ctx: ScanContext) -> RuleResult:
    res = RuleResult("R1", "retired-subsystem resurrection")
    res.checked = len(RETIRED_PATHS)
    for kind, value in RETIRED_PATHS:
        if kind == "dir":
            prefix = value.rstrip("/")
            for rel in ctx.files:
                if rel == prefix or rel.startswith(prefix + "/"):
                    res.violations.append(Violation("R1", rel, None, "retired path resurrected"))
        else:
            for rel in ctx.files:
                if fnmatch.fnmatchcase(rel, value):
                    res.violations.append(Violation("R1", rel, None, "retired path resurrected"))
    return res


def _basename(rel: str) -> str:
    return rel.rsplit("/", 1)[-1]


def _is_test_file(rel: str) -> bool:
    parts = rel.split("/")
    if any(p in ("test", "tests") for p in parts[:-1]):
        return True
    base = parts[-1]
    return base.startswith("test_") or re.match(r".*_test\.(py|rs|js|cjs|sh)$", base) is not None


def rule_r2_test_hygiene(ctx: ScanContext) -> RuleResult:
    res = RuleResult("R2", "test hygiene")
    res.checked = 1
    text_exts = (".py", ".rs", ".js", ".cjs", ".c", ".h", ".cpp", ".sh")
    for rel in ctx.files:
        if rel.startswith("deploy/test/") and rel.endswith(".py"):
            base = _basename(rel)
            if not (fnmatch.fnmatchcase(base, "test_*.py") or base == "conftest.py"):
                res.violations.append(Violation("R2", rel, None, "non-test file in deploy/test"))
        if _is_test_file(rel) and rel.endswith(text_exts):
            lines = ctx.read_lines(rel)
            if lines is None:
                res.errors.append(RuleError("R2", f"cannot read {rel}"))
                continue
            for i, line in enumerate(lines, start=1):
                for marker in HOST_PATH_MARKERS:
                    if marker in line:
                        res.violations.append(Violation("R2", rel, i, "host-specific path in test"))
                        break
    return res


_EPRINTLN_RE = re.compile(r"(?<![A-Za-z0-9_!])(?:eprintln|println)\s*!")


def _is_print_call(node: ast.AST) -> bool:
    if not isinstance(node, ast.Call):
        return False
    target = node.func
    if isinstance(target, ast.Name):
        return target.id == "print"
    return (
        isinstance(target, ast.Attribute)
        and target.attr == "print"
        and isinstance(target.value, ast.Name)
        and target.value.id == "builtins"
    )


def rule_r3_log_discipline(ctx: ScanContext) -> RuleResult:
    res = RuleResult("R3", "logging discipline")
    res.checked = 1
    for rel in ctx.files:
        if not rel.endswith(".rs"):
            continue
        if not rel.startswith("Master/Web-Next/src/"):
            continue
        if _basename(rel) == RUST_LOG_FILE or _is_test_file(rel):
            continue
        lines = ctx.read_lines(rel)
        if lines is None:
            res.errors.append(RuleError("R3", f"cannot read {rel}"))
            continue
        code_lines, cfg_ranges = strip_rust(lines)
        for i, code in enumerate(code_lines):
            if _in_ranges(i, cfg_ranges):
                continue
            if _EPRINTLN_RE.search(code):
                res.violations.append(Violation("R3", rel, i + 1, "raw eprintln!/println! in production"))
    for rel in ctx.files:
        if not rel.endswith(".py") or not rel.startswith(PYTHON_LOG_SCOPES):
            continue
        if _is_test_file(rel) or rel.startswith(ROS_CLI_SCRIPTS) or rel == ASR_STDOUT_ADAPTER:
            continue
        tree = ctx.parse_python(rel, res)
        if tree is None:
            continue
        for lineno in sorted({node.lineno for node in ast.walk(tree) if _is_print_call(node)}):
            res.violations.append(Violation("R3", rel, lineno, "raw print call in production"))
    return res


_SERVICE_PACKAGES = frozenset({"Gateway", "OTA", "BLE"})


def _python_imports(tree: ast.AST, package: tuple[str, ...]):
    """Yield the line, module and optional member of each static import.
    返回每个静态导入的行号、模块和可选成员。
    """
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                yield node.lineno, tuple(alias.name.split(".")), ""
        elif isinstance(node, ast.ImportFrom):
            if node.level > len(package):
                continue
            prefix = package[:len(package) - node.level + 1] if node.level else ()
            module = prefix + (tuple(node.module.split(".")) if node.module else ())
            for alias in node.names:
                yield node.lineno, module, alias.name


def rule_r4_boundaries_and_size(ctx: ScanContext) -> RuleResult:
    res = RuleResult("R4", "module boundary + size ratchet")
    res.checked = 1
    # Services use shared code and communicate across their wire contracts.
    # 服务依赖共享代码，并通过对外协议互通。
    sources: dict[tuple[str, ...], str] = {}
    for rel in ctx.files:
        parts = rel.split("/")
        if len(parts) < 3 or parts[0] != "Master" or not rel.endswith(".py"):
            continue
        owner = parts[1]
        if owner == "iir_common" or (owner in _SERVICE_PACKAGES and not _is_test_file(rel)):
            module = tuple(parts[1:-1])
            if parts[-1] != "__init__.py":
                module += (parts[-1].removesuffix(".py"),)
            sources[module] = rel

    dependencies: dict[tuple[str, ...], dict[tuple[str, ...], int]] = {}
    for module, rel in sources.items():
        owner = module[0]
        tree = ctx.parse_python(rel, res)
        if tree is None:
            continue
        imports: set[tuple[int, str]] = set()
        edges: dict[tuple[str, ...], int] = {}
        package = tuple(rel.split("/")[:-1])
        for lineno, imported, member in _python_imports(tree, package):
            base = imported[1:] if imported[:1] == ("Master",) else imported
            candidate = base + (member,) if member else base
            if candidate and (candidate[0] != "app" or imported[:1] != ("Master",)):
                imports.add((lineno, candidate[0]))
            # Prefer a known submodule in `from package import submodule`.
            # 对 from package import submodule 优先解析已知子模块。
            target = candidate if candidate in sources else base
            if target in sources:
                edges.setdefault(target, lineno)
                for depth in range(1, len(target)):
                    parent = target[:depth]
                    # The importer's own package hierarchy is already entered.
                    # 发起导入的模块所在包层级已经开始初始化。
                    if parent != module[:depth] and sources.get(parent, "").endswith("/__init__.py"):
                        edges.setdefault(parent, lineno)
        dependencies[module] = edges
        for lineno, service in sorted(imports):
            if service == "app":
                res.violations.append(Violation(
                    "R4", rel, lineno,
                    "unqualified service import app (use a relative or service-qualified import)",
                ))
            elif owner == "iir_common" and service in _SERVICE_PACKAGES:
                res.violations.append(Violation("R4", rel, lineno, f"reverse dependency on {service}"))
            elif service in _SERVICE_PACKAGES and service != owner:
                res.violations.append(Violation("R4", rel, lineno, f"cross-service dependency on {service}"))

    try:
        TopologicalSorter(dependencies).prepare()
    except CycleError as exc:
        # graphlib lists prerequisites first, so reverse the cycle to follow imports.
        # graphlib 将前置依赖排在前面，反向后按照源码导入顺序呈现。
        cycle = exc.args[1][::-1]
        locations = [f"{sources[src]}:{dependencies[src][dst]}" for src, dst in zip(cycle, cycle[1:])]
        res.violations.append(Violation(
            "R4", sources[cycle[0]], dependencies[cycle[0]][cycle[1]],
            "static Python import cycle: " + " -> ".join([*locations, sources[cycle[0]]]),
        ))
    # Size ratchet: ros/*.rs (exclude tests.rs) and web/js/*.js.
    for rel in ctx.files:
        if re.match(r"^Master/Web-Next/src/ros/[^/]+\.rs$", rel):
            if _basename(rel) == "tests.rs":
                continue
            n = _line_count(ctx, rel)
            if n is not None and n > ROS_RS_MAX_LINES:
                res.violations.append(Violation("R4", rel, None, f"{n} lines exceeds {ROS_RS_MAX_LINES}"))
        elif re.match(r"^Master/Web-Next/web/js/[^/]+\.js$", rel):
            n = _line_count(ctx, rel)
            if n is not None and n > WEB_JS_MAX_LINES:
                res.violations.append(Violation("R4", rel, None, f"{n} lines exceeds {WEB_JS_MAX_LINES}"))
    return res


def _line_count(ctx: ScanContext, rel: str) -> int | None:
    lines = ctx.read_lines(rel)
    return None if lines is None else len(lines)


_ENV_NAME = re.compile(r"[A-Za-z_][A-Za-z0-9_]*")
_ENV_RUST_RE = re.compile(r'env::var(?:_os)?\(\s*"([A-Za-z_][A-Za-z0-9_]*)"')
_ENV_SHELL_RE = re.compile(r"\$\{?([A-Za-z_][A-Za-z0-9_]*)\}?")
_ENV_SCHEMA_PATH = "deploy/ENV_SCHEMA.md"
_ENV_SCHEMA_HEADER = "| 变量名 | 所属服务 | 默认值 | 是否必填 | 旧名兼容 |"
_ENV_SCHEMA_SEPARATOR = re.compile(r"(?:\| *:?-+:? *){5}\|")
_ENV_SCHEMA_FENCE = re.compile(r"^ {0,3}(`{3,}|~{3,})(.*)$")
_ENV_SCHEMA_RAW_HTML = re.compile(r"^ {0,3}<(pre|script|style|textarea)(?=\s|>|$)", re.I)
_ENV_SCHEMA_VARIABLE = re.compile(r"`([A-Z_][A-Z0-9_]*)`")
_ENV_SCHEMA_NAMES = re.compile(r"`[A-Z_][A-Z0-9_]*`(?: */ *`[A-Z_][A-Z0-9_]*`)*")


def _python_environment_names(tree: ast.Module) -> Iterator[str]:
    """Read literal keys from the direct Python environment access forms."""
    for node in ast.walk(tree):
        match node:
            case ast.Subscript(value=ast.Attribute(value=ast.Name(id="os"), attr="environ"),
                               slice=ast.Constant(value=str() as name)):
                yield name
            case ast.Call(func=ast.Name(id="getenv") | ast.Attribute(value=ast.Name(id="os"), attr="getenv"),
                          args=[ast.Constant(value=str() as name), *_]):
                yield name
            case ast.Call(func=ast.Attribute(value=ast.Attribute(value=ast.Name(id="os"), attr="environ"),
                                             attr="get" | "setdefault" | "pop"),
                          args=[ast.Constant(value=str() as name), *_]):
                yield name


def _env_candidates(ctx: ScanContext, result: RuleResult, rel: str) -> set[str]:
    if rel.endswith(".py"):
        tree = ctx.parse_python(rel, result)
        return set() if tree is None else set(_python_environment_names(tree))

    text = ctx.read_text(rel)
    if text is None:
        return set()
    if rel.endswith(".rs"):
        return set(_ENV_RUST_RE.findall(text))
    names = set(_ENV_SHELL_RE.findall(text))
    if rel.endswith(".service"):
        names.update(_systemd_environment_names(text.splitlines()))
    return names


def _systemd_environment_names(lines: list[str]) -> set[str]:
    """Find every assignment name in systemd Environment= directives.

    systemd permits several quoted or unquoted assignments on one directive
    and backslash-continued directives. Parse its whitespace-separated words
    so assignments inside a quoted value are not mistaken for new variables.
    """
    names: set[str] = set()
    for section, key, value in _systemd_directives(lines):
        if (section, key) != ("Service", "Environment"):
            continue
        try:
            words = shlex.split(value, comments=False, posix=True)
        except ValueError:
            continue
        for word in words:
            name, separator, _value = word.partition("=")
            if separator and _ENV_NAME.fullmatch(name):
                names.add(name)
    return names


def _registered_env_names(lines: list[str]) -> set[str]:
    """Read the first column of top-level registry tables outside examples.
    读取示例以外的顶层登记表首列。
    """
    names: set[str] = set()
    fence = ""
    html_end = ""
    in_table = False
    for index, raw_line in enumerate(lines):
        line = raw_line.rstrip()
        if fence:
            marker = _ENV_SCHEMA_FENCE.match(line)
            if marker and marker[1].startswith(fence) and not marker[2]:
                fence = ""
            continue
        if html_end:
            if html_end in line.lower():
                html_end = ""
            continue
        marker = _ENV_SCHEMA_FENCE.match(line)
        if marker:
            fence = marker[1]
            in_table = False
            continue
        raw_html = _ENV_SCHEMA_RAW_HTML.match(line)
        if raw_html or line.lstrip().startswith("<!--"):
            end = f"</{raw_html[1].lower()}>" if raw_html else "-->"
            if end not in line.lower():
                html_end = end
            in_table = False
            continue
        if line == _ENV_SCHEMA_HEADER:
            in_table = index + 1 < len(lines) and bool(_ENV_SCHEMA_SEPARATOR.fullmatch(lines[index + 1].rstrip()))
            continue
        if not line.startswith("|"):
            in_table = False
        if in_table:
            column = line.split("|", 2)[1].strip()
            if _ENV_SCHEMA_NAMES.fullmatch(column):
                names.update(_ENV_SCHEMA_VARIABLE.findall(column))
    return names


def rule_r5_env_prefix(ctx: ScanContext) -> RuleResult:
    res = RuleResult("R5", "env-var prefix anti-proliferation")
    res.checked = 1
    registry = ctx.read_lines(_ENV_SCHEMA_PATH)
    if registry is None:
        res.errors.append(RuleError("R5", f"cannot read {_ENV_SCHEMA_PATH}"))
        return res
    registered_names = _registered_env_names(registry)
    if not registered_names:
        res.errors.append(RuleError("R5", f"no variable rows in {_ENV_SCHEMA_PATH}"))
        return res

    for rel in ctx.files:
        if not rel.endswith((".py", ".rs", ".sh", ".service")):
            continue
        for name in _env_candidates(ctx, res, rel) - registered_names:
            if name.startswith(("OPI_", "WEB_")) and _ENV_NAME.fullmatch(name):
                res.violations.append(
                    Violation("R5", rel, None, f"unregistered {name} env var; use IIR_*")
                )
    return res


def rule_r6_systemd_boundary(ctx: ScanContext) -> RuleResult:
    res = RuleResult("R6", "independent-service boundary")
    for unit, independent_unit in ((IIR_TARGET, OTA_AGENT_UNIT), (OTA_AGENT_UNIT, IIR_TARGET)):
        path = f"{SYSTEMD_DIR}/{unit}"
        res.checked += 1
        lines = ctx.read_lines(path)
        if lines is None:
            res.errors.append(RuleError("R6", f"cannot read {path}"))
            continue
        unit_directives: dict[str, set[str]] = {}
        install_directives: dict[str, set[str]] = {}
        for section, key, value in _systemd_directives(lines):
            if section == "Unit":
                # Unit dependencies accumulate even when an assignment is empty.
                unit_directives.setdefault(key, set()).update(value.split())
            elif section == "Install" and key in INSTALL_LIFECYCLE_DIRECTIVES:
                if value:
                    install_directives.setdefault(key, set()).update(_systemd_install_words(value))
                else:
                    install_directives.pop(key, None)
        for key in UNIT_LIFECYCLE_DIRECTIVES:
            dependencies = unit_directives.get(key, ())
            if unit == OTA_AGENT_UNIT and key == "PartOf" and dependencies:
                res.violations.append(Violation("R6", path, None, "OTA must not use PartOf="))
            elif independent_unit in dependencies:
                res.violations.append(Violation("R6", path, None, f"{key}= must not include {independent_unit}"))
        for key in INSTALL_LIFECYCLE_DIRECTIVES:
            if independent_unit in install_directives.get(key, ()):
                res.violations.append(
                    Violation("R6", path, None, f"[Install] {key}= must not include {independent_unit}")
                )
        if unit == IIR_TARGET:
            if CHASSIS_UNIT not in unit_directives.get("Wants", ()):
                res.violations.append(Violation("R6", path, None, f"Wants= must include {CHASSIS_UNIT}"))
            for key in ("Requires", "RequiresOverridable", "Requisite", "RequisiteOverridable", "BindsTo", "Conflicts"):
                if CHASSIS_UNIT in unit_directives.get(key, ()):
                    res.violations.append(Violation("R6", path, None, f"{key}= must not include {CHASSIS_UNIT}"))
    return res


RULES = (
    rule_r1_retired,
    rule_r2_test_hygiene,
    rule_r3_log_discipline,
    rule_r4_boundaries_and_size,
    rule_r5_env_prefix,
    rule_r6_systemd_boundary,
)


# ---------------------------------------------------------------------------
# Orchestration / 编排
# ---------------------------------------------------------------------------

def run_checks(root: Path) -> tuple[str, list[RuleResult]]:
    try:
        source, files = resolve_inventory(root)
    except subprocess.TimeoutExpired as exc:
        result = RuleResult("R1", "repository inventory")
        result.errors.append(RuleError("R1", f"git ls-files timed out after {exc.timeout} seconds"))
        return "git", [result]
    ctx = ScanContext(root=root, source=source, files=files)
    results: list[RuleResult] = []
    for func in RULES:
        try:
            results.append(func(ctx))
        except Exception as exc:  # pragma: no cover - defensive: keep other rules running
            rule_id = getattr(func, "__name__", "R?").upper().replace("RULE_", "")[:2]
            r = RuleResult(rule_id, "rule crashed")
            r.errors.append(RuleError(rule_id, f"rule crashed: {exc}"))
            results.append(r)
    return source, results


def build_report(root: Path, source: str, results: list[RuleResult]) -> dict:
    violations = []
    errors = []
    summary = {}
    for r in results:
        summary[r.rule] = {"checked": r.checked, "hits": len(r.violations), "errors": len(r.errors)}
        for v in r.violations:
            violations.append({"rule": v.rule, "path": v.path, "line": v.line, "message": v.message})
        for e in r.errors:
            errors.append({"rule": e.rule, "message": e.message})
    violations.sort(key=lambda d: (int(d["rule"][1:]), d["path"], d["line"] or 0, d["message"]))
    if errors:
        exit_code = 2
    elif violations:
        exit_code = 1
    else:
        exit_code = 0
    return {
        "root": root.as_posix(),
        "source": source,
        "violations": violations,
        "errors": errors,
        "summary": summary,
        "exit_code": exit_code,
    }


def print_text_report(report: dict) -> None:
    print(f"source={report['source']}")
    parts = []
    for rule in ("R1", "R2", "R3", "R4", "R5", "R6"):
        s = report["summary"].get(rule, {})
        parts.append(f"{rule} checked={s.get('checked', 0)} hits={s.get('hits', 0)}")
    print("SUMMARY " + " | ".join(parts))
    for v in report["violations"]:
        loc = v["path"] if v["line"] is None else f"{v['path']}:{v['line']}"
        print(f"[{v['rule']}] {loc}: {v['message']}")
    for e in report["errors"]:
        print(f"[{e['rule']}] ERROR: {e['message']}")
    if report["exit_code"] == 0:
        print("ARCH CHECK PASSED (R1-R6)")
    elif report["exit_code"] == 1:
        print(f"ARCH CHECK FAILED: {len(report['violations'])} violation(s)")
    else:
        print("ARCH CHECK ERROR: rule execution error(s)")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Machine-enforced architecture gate (R1-R6).")
    parser.add_argument("--root", default=str(Path(__file__).resolve().parent.parent),
                        help="Repository root to scan (default: repo containing scripts/).")
    parser.add_argument("--json", action="store_true", help="Emit machine-readable JSON.")
    args = parser.parse_args(argv)

    root = Path(args.root).resolve()
    if not root.is_dir():
        print("ARCH CHECK ERROR: root not found", file=sys.stderr)
        return 2

    source, results = run_checks(root)
    report = build_report(root, source, results)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print_text_report(report)
    return report["exit_code"]


if __name__ == "__main__":
    sys.exit(main())
