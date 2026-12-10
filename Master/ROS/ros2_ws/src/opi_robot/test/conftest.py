"""让 `import opi_robot` 解析到本仓库源码目录，无需安装。"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(HERE)
for path in (SRC, HERE, os.path.join(os.path.dirname(SRC), 'iir_lidar_geometry')):
    if path not in sys.path:
        sys.path.insert(0, path)

import fake_ros  # noqa: E402

fake_ros.install()

# ---------------------------------------------------------------------------
# 雷达测距过期判定用单调时钟。
#
# reader 的 ``stale_point_age`` 判定必须走 ``time.monotonic()``，不走 ROS 时钟。
# 本机与 CI 用真实墙钟会让"推进 1.6 秒"变成真的等 1.6 秒，测试也不可控。
# 因此每个测试前把 reader 模块内的 ``time`` 换成可控替身，
# 并在测试结束复位，避免跨用例串味。
# ---------------------------------------------------------------------------
import pytest  # noqa: E402

import lidar_fixtures  # noqa: E402
from opi_robot.fusion_node import fusion_node as _fusion_node  # noqa: E402
from opi_robot.lidar_node import reader as _reader  # noqa: E402


@pytest.fixture(autouse=True)
def _fake_monotonic(monkeypatch):
    import types

    start = 1000.0
    lidar_fixtures.set_monotonic(start)
    monkeypatch.setattr(
        _reader, 'time',
        types.SimpleNamespace(monotonic=lidar_fixtures.monotonic))
    # Keep FusionNode's module-scoped monotonic clock aligned with FakeClock.
    # 让 FusionNode 的模块级单调时钟与 FakeClock 保持同步。
    monkeypatch.setattr(
        _fusion_node, 'monotonic', fake_ros.current_monotonic, raising=False)
    yield lidar_fixtures
    lidar_fixtures.set_monotonic(start)
