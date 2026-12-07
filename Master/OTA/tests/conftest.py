"""Pytest path bootstrap for the OTA agent test suite.
OTA 代理测试套件的 Pytest 路径引导。
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
# Make the shared iir_common package importable in offline pytest runs.
# 让共享的 iir_common 包在离线 pytest 运行下可被导入。
MASTER = Path(__file__).resolve().parents[2]
if str(MASTER) not in sys.path:
    sys.path.insert(0, str(MASTER))
