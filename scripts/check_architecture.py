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
      (excluding inline #[cfg(test)] modules, test files and logging.rs);
      no direct print or builtins.print calls in Gateway, OTA, BLE, ROS packages or iir_common. The opi_robot CLI
      scripts and the interaction ASR adapter keep their output contracts.
  R4  Module boundary + size ratchet: production Python services are independent;
      iir_common must not import Gateway/OTA/BLE; no unqualified app imports;
      explicit static imports among these Python modules must be acyclic;
      ros/*.rs (not tests.rs) and web/js/*.js must be <= 800 lines.
  R5  Env-var prefix anti-proliferation: new OPI_*/WEB_* env accesses must be
      registry-approved (deploy/ENV_SCHEMA.md); new names use IIR_*.
  R6  Independent-service boundary: no direct lifecycle coupling between
      iir.target and OTA in [Unit] or [Install]; iir.target pulls in the chassis via Wants=.
  R7  Doc & plan hygiene: block version-controlled plan/archive/handoff/screenshot
      directories and verify relative Markdown links in AGENTS.md and docs/README.md.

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
    ("glob", "Master/ROS/ros2_ws/src/iir_navigation/include/iir_navigation/vision_obstacle_layer.hpp"),
    ("glob", "Master/ROS/ros2_ws/src/iir_navigation/src/vision_obstacle_layer.cpp"),
    ("glob", "Master/ROS/ros2_ws/src/iir_navigation/test/vision_layer_probe.cpp"),
    ("dir", "Master/ROS/ros2_ws/src/opi_robot/opi_robot/web_node"),
    ("glob", "Master/Web-Next/deploy/c50c-*.service"),
    ("glob", "output/wp4-depth-static-*"),
    ("dir", "Drivers/BSP/d50a_rs485"),
    ("dir", "Drivers/BSP/sos_button"),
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


_RUST_NON_CODE = re.compile(
    r'''//|/\*|(?<!\w)(?:br|cr|r)(?P<hashes>#{0,255})"|"'''
    r"|'(?:\\(?:u\{[0-9a-fA-F_]+\}|x[0-9a-fA-F]{2}|[^\n])|[^\\'\n])'"
)
_RUST_COMMENT_DELIMITER = re.compile(r"/\*|\*/")
_RUST_STRING_DELIMITER = re.compile(r'\\[\s\S]|"')
_RUST_CFG_TEST = re.compile(r"#\s*\[\s*cfg\s*\(\s*test\s*,?\s*\)\s*\]")
_RUST_OUTER_ATTRIBUTE = re.compile(r"\s*#\s*\[")
_RUST_MODULE_BODY = re.compile(r"\s*(?:pub\s+|pub\s*\([^)]*\)\s*)?mod\s+(?:r#)?\w+\s*\{")
_RUST_BRACKETS = re.compile(r"[\[\]]")
_RUST_BRACES = re.compile(r"[{}]")
_NON_NEWLINE = re.compile(r"[^\n]")


def _balanced_end(delimiters: re.Pattern[str], text: str, start: int, opener: str) -> int | None:
    depth = 1
    for token in delimiters.finditer(text, start):
        depth += 1 if token[0] == opener else -1
        if depth == 0:
            return token.end()
    return None


def _rust_code(text: str) -> str:
    """Mask Rust comments and literals, preserving offsets and line breaks."""
    chunks = []
    start = 0
    while match := _RUST_NON_CODE.search(text, start):
        chunks.append(text[start:match.start()])
        token = match[0]
        end = match.end()
        if token == "//":
            newline = text.find("\n", end)
            end = newline if newline != -1 else len(text)
        elif token == "/*":
            end = _balanced_end(_RUST_COMMENT_DELIMITER, text, end, "/*") or len(text)
        elif match["hashes"] is not None:
            closing = '"' + match["hashes"]
            close_at = text.find(closing, end)
            end = close_at + len(closing) if close_at != -1 else len(text)
        elif token == '"':
            end = next((close.end() for close in _RUST_STRING_DELIMITER.finditer(text, end)
                        if close[0] == '"'), len(text))
        chunks.append(_NON_NEWLINE.sub(" ", text[match.start():end]))
        start = end
    chunks.append(text[start:])
    return "".join(chunks)


def _rust_production_code(text: str) -> str:
    """Mask inline test modules using the same lexical view as the log check."""
    code = _rust_code(text)
    chunks = []
    start = 0
    for cfg in _RUST_CFG_TEST.finditer(code):
        if cfg.start() < start:
            continue
        item = cfg.end()
        while attribute := _RUST_OUTER_ATTRIBUTE.match(code, item):
            item = _balanced_end(_RUST_BRACKETS, code, attribute.end(), "[")
            if item is None:
                break
        if item is None:
            continue
        module = _RUST_MODULE_BODY.match(code, item)
        if module is None:
            continue
        end = _balanced_end(_RUST_BRACES, code, module.end(), "{")
        if end is not None:
            chunks.append(code[start:module.end()])
            chunks.append(_NON_NEWLINE.sub(" ", code[module.end():end]))
            start = end
    chunks.append(code[start:])
    return "".join(chunks)


_SYSTEMD_WHITESPACE = " \t\n\r"


def _systemd_directives(text: str) -> Iterator[tuple[str, str, str]]:
    """Yield (section, key, raw value) after joining systemd logical lines."""
    section = ""
    continuation = ""
    for raw in [*text.split('\n'), ""]:
        if raw.lstrip(_SYSTEMD_WHITESPACE).startswith(("#", ";")):
            continue
        line = continuation + raw
        trailing_backslashes = len(line) - len(line.rstrip("\\"))
        if trailing_backslashes % 2:
            continuation = line[:-1] + " "
            continue
        continuation = ""
        line = line.strip(_SYSTEMD_WHITESPACE)
        if line.startswith("[") and line.endswith("]"):
            section = line[1:-1]
        elif section:
            key, separator, value = line.partition("=")
            if separator:
                yield section, key.strip(_SYSTEMD_WHITESPACE), value.strip(_SYSTEMD_WHITESPACE)


_SYSTEMD_SIMPLE_ESCAPES = dict(zip("abfnrtv\\\"'s", b"\a\b\f\n\r\t\v\\\"' "))
_SYSTEMD_NUMERIC_ESCAPE = re.compile(r"x[0-9a-fA-F]{2}|u[0-9a-fA-F]{4}|U[0-9a-fA-F]{8}|[0-7]{3}")


def _systemd_valid_codepoint(point: int) -> bool:
    return (point <= 0x10FFFF and not 0xD800 <= point <= 0xDFFF
            and not 0xFDD0 <= point <= 0xFDEF and (point & 0xFFFF) < 0xFFFE)


def _systemd_c_escape(value: str, start: int) -> tuple[bytes, int] | None:
    """Read one systemd C escape after the backslash, preserving byte escapes."""
    if start < len(value) and value[start] in _SYSTEMD_SIMPLE_ESCAPES:
        return bytes([_SYSTEMD_SIMPLE_ESCAPES[value[start]]]), start + 1
    match = _SYSTEMD_NUMERIC_ESCAPE.match(value, start)
    if match is None:
        return None
    kind = value[start]
    point = int(match[0], 8) if kind in '01234567' else int(match[0][1:], 16)
    if point == 0:
        return None
    if kind in 'uU':
        # v249 decodes \u as 16-bit data even for an invalid codepoint. Such
        # a word fails UTF-8 validation, but later words are still consumed.
        if kind == 'U' and not _systemd_valid_codepoint(point):
            return None
        return chr(point).encode('utf-8', errors='surrogatepass'), match.end()
    if point > 255:
        return None
    return bytes([point]), match.end()


def _systemd_words(value: str, *, c_unescape: bool) -> Iterator[bytes]:
    """Read systemd words up to the first malformed token.

    Environment= decodes C escapes and [Install] lists retain backslashes.
    Both consume complete words before a malformed word, including empty quotes.
    """
    quote = ''
    word = bytearray()
    started = False
    index = 0
    while index < len(value):
        char = value[index]
        index += 1
        if not quote and char in _SYSTEMD_WHITESPACE:
            if started:
                yield bytes(word)
                word.clear()
                started = False
            continue
        started = True
        if c_unescape and char == '\\':
            escaped = _systemd_c_escape(value, index)
            if escaped is None:
                return
            data, index = escaped
            word.extend(data)
        elif quote and char == quote:
            quote = ''
        elif not quote and char in "\"'":
            quote = char
        else:
            word.extend(char.encode('utf-8'))
    if started and not quote:
        yield bytes(word)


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
        text = ctx.read_text(rel)
        if text is None:
            res.errors.append(RuleError("R3", f"cannot read {rel}"))
            continue
        for i, code in enumerate(_rust_production_code(text).split("\n"), start=1):
            if _EPRINTLN_RE.search(code):
                res.violations.append(Violation("R3", rel, i, "raw eprintln!/println! in production"))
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
        names.update(_systemd_environment_names(text))
    return names


def _systemd_environment_names(text: str) -> set[str]:
    """Find every assignment name in systemd Environment= directives.

    systemd permits several quoted or unquoted assignments on one directive
    and backslash-continued directives. Parse its whitespace-separated words
    so assignments inside a quoted value are not mistaken for new variables.
    """
    names: set[str] = set()
    for section, key, value in _systemd_directives(text):
        if (section, key) != ("Service", "Environment"):
            continue
        for word in _systemd_words(value, c_unescape=True):
            try:
                name, separator, env_value = word.decode('utf-8').partition('=')
            except UnicodeDecodeError:
                continue
            if (separator and _ENV_NAME.fullmatch(name)
                    and all(_systemd_valid_codepoint(ord(char)) for char in env_value)):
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
        text = ctx.read_text(path)
        if text is None:
            res.errors.append(RuleError("R6", f"cannot read {path}"))
            continue
        unit_directives: dict[str, set[str]] = {}
        install_directives: dict[str, set[str]] = {}
        for section, key, value in _systemd_directives(text):
            if section == "Unit":
                # Unit dependencies accumulate even when an assignment is empty.
                unit_directives.setdefault(key, set()).update(value.split())
            elif section == "Install" and key in INSTALL_LIFECYCLE_DIRECTIVES:
                if value:
                    words = _systemd_words(value, c_unescape=False)
                    install_directives.setdefault(key, set()).update(word.decode('utf-8') for word in words)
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



# ---------------------------------------------------------------------------
# R7 — Documentation & plan anti-bloat gate / 文档与计划防膨胀门禁
# ---------------------------------------------------------------------------
_R7_BLOCKED_GLOBS: tuple[str, ...] = (
    "AI_EXECUTION_PLAN.md",
    "docs/architecture/progress.md",
    "docs/00_Global/REFACTOR_PROGRESS.md",
    "docs/00_Global/SESSION_HANDOFF*.md",
    "docs/00_Global/STAGE4_*.md",
    "docs/00_Global/WP*.md",
    "docs/00_Global/FLEET_OTA_MASTER_BUNDLE_REVIEW.md",
    "docs/00_Global/交接模板.md",
    "docs/WP4/*",
    "docs/WP4/**",
    "docs/evidence/*",
    "docs/evidence/**",
    "Master/Web-Next/docs/*",
    "Master/Web-Next/docs/**",
    "docs/Web/HANDOVER.md",
    "docs/ROS2/FIX-03_BASELINE_REVIEW.md",
    "docs/ROS2/ORANGE_PI_SECTION3_RESULTS.md",
    "docs/STM32/CHASSIS_ENCODER_AND_SAFETY_AUDIT_*.md",
    ".github/skills/.gitkeep",
    "**/plans/**",
    "**/archive/**",
    "**/archives/**",
    "**/HANDOVER*.md",
    "**/SESSION_HANDOFF*.md",
)

_R7_LINK_CHECK_DOCS: tuple[str, ...] = (
    "AGENTS.md",
    "docs/README.md",
)

_R7_MD_LINK_RE = re.compile(r"\[[^\]]+\]\(([^)#]+)")


def _matches_r7_blocked(rel_path: str) -> str | None:
    norm = rel_path.replace("\\", "/")
    parts = norm.split("/")
    for pat in _R7_BLOCKED_GLOBS:
        if pat.startswith("**/") and pat.endswith("/**"):
            seg = pat[3:-3]
            if seg in parts[:-1]:
                return pat
        elif pat.startswith("**/"):
            if fnmatch.fnmatch(parts[-1], pat[3:]):
                return pat
        elif pat.endswith("/**"):
            prefix = pat[:-3]
            if norm.startswith(prefix + "/"):
                return pat
        elif fnmatch.fnmatch(norm, pat):
            return pat
    return None


def rule_r7_doc_hygiene(ctx: ScanContext) -> RuleResult:
    res = RuleResult("R7", "doc & plan hygiene")
    res.checked = len(ctx.files)
    for rel in ctx.files:
        pat = _matches_r7_blocked(rel)
        if pat is not None:
            res.violations.append(
                Violation("R7", rel, None, f"blocked plan/archive/handoff/screenshot path ({pat})")
            )

    for doc_rel in _R7_LINK_CHECK_DOCS:
        doc_path = ctx.root / doc_rel
        if not doc_path.is_file():
            continue
        try:
            text = doc_path.read_text(encoding="utf-8")
        except OSError as exc:
            res.errors.append(RuleError("R7", f"cannot read {doc_rel}: {exc}"))
            continue
        for lineno, line in enumerate(text.splitlines(), start=1):
            for match in _R7_MD_LINK_RE.finditer(line):
                target = match.group(1).strip()
                if not target or target.startswith(("http://", "https://", "mailto:")):
                    continue
                resolved = (doc_path.parent / target).resolve()
                if not resolved.exists():
                    res.violations.append(
                        Violation("R7", doc_rel, lineno, f"broken relative link: {target}")
                    )
    return res


RULES = (
    rule_r1_retired,
    rule_r2_test_hygiene,
    rule_r3_log_discipline,
    rule_r4_boundaries_and_size,
    rule_r5_env_prefix,
    rule_r6_systemd_boundary,
    rule_r7_doc_hygiene,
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
    for rule in ("R1", "R2", "R3", "R4", "R5", "R6", "R7"):
        s = report["summary"].get(rule, {})
        parts.append(f"{rule} checked={s.get('checked', 0)} hits={s.get('hits', 0)}")
    print("SUMMARY " + " | ".join(parts))
    for v in report["violations"]:
        loc = v["path"] if v["line"] is None else f"{v['path']}:{v['line']}"
        print(f"[{v['rule']}] {loc}: {v['message']}")
    for e in report["errors"]:
        print(f"[{e['rule']}] ERROR: {e['message']}")
    if report["exit_code"] == 0:
        print("ARCH CHECK PASSED (R1-R7)")
    elif report["exit_code"] == 1:
        print(f"ARCH CHECK FAILED: {len(report['violations'])} violation(s)")
    else:
        print("ARCH CHECK ERROR: rule execution error(s)")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Machine-enforced architecture gate (R1-R7).")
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
