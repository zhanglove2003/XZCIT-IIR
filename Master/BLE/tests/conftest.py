"""Shared test bootstrap for the BLE provisioning package.

Adds the repository root, ``Master`` and ``Master/BLE`` to ``sys.path`` so the
top-level ``app`` package and the shared ``iir_common`` package import cleanly
under plain ``pytest`` without an explicit ``PYTHONPATH``.
BLE 配网测试共享引导：将仓库根、``Master`` 与 ``Master/BLE`` 加入
``sys.path``，使顶层 ``app`` 包与共享 ``iir_common`` 在裸 ``pytest`` 下可直接导入。
"""

from __future__ import annotations

import sys
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[3]
_MASTER = _REPO_ROOT / 'Master'
_BLE = _MASTER / 'BLE'

for _entry in (str(_REPO_ROOT), str(_MASTER), str(_BLE)):
    if _entry not in sys.path:
        sys.path.insert(0, _entry)