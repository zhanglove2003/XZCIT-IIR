"""The motion guard can import with the shared lidar geometry alone."""

from pathlib import Path
import subprocess
import sys


def test_motion_guard_does_not_need_opi_robot():
    package = Path(__file__).resolve().parents[1]
    probe = """
import importlib.util
import sys

sys.path[:0] = sys.argv[1:]
assert importlib.util.find_spec('opi_robot') is None
from c50c_uart3 import motion_guard
from iir_lidar_geometry.geometry import Sector
assert motion_guard.Sector is Sector
"""
    result = subprocess.run(
        [sys.executable, '-I', '-S', '-B', '-X', 'utf8', '-c', probe,
         str(package), str(package.parent / 'iir_lidar_geometry')],
        capture_output=True, encoding='utf-8', timeout=10,
    )
    assert result.returncode == 0, result.stderr
