"""Run the BLE provisioning daemon with ``python -m app``.
使用 ``python -m app`` 运行 BLE 配网守护进程。
"""

from __future__ import annotations

from .main import main

if __name__ == '__main__':
    raise SystemExit(main())