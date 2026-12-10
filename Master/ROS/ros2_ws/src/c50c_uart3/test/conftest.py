"""测试路径引导与 ROS 运行时/消息类型隔离。

Test path bootstrap plus ROS runtime/message-type isolation.

Many legacy unit tests inject fake modules (``rclpy``, ``std_msgs.msg``,
``rclpy.qos.qos_profile_sensor_data``, ...) into ``sys.modules`` to run without a
ROS graph. If any of them leaks past its test, later tests in the same pytest
process break in confusing ways (``_TYPE_SUPPORT`` missing, ``Expected
QoSProfile``, ``Context.init() must only be called once``). This module captures
the real modules/attributes at import time and restores them before every test.

许多历史单元测试会向 ``sys.modules`` 注入伪模块（``rclpy``、``std_msgs.msg``、
``rclpy.qos.qos_profile_sensor_data`` 等）以脱离 ROS 图运行。若泄漏到后续用例，
同进程其它测试会以难懂的方式失败（_TYPE_SUPPORT 缺失、QoSProfile 类型不符、
Context 重复初始化）。本模块在导入时捕获真实模块/属性，并在每个用例前还原。
"""
import importlib
import sys
from pathlib import Path

import pytest

TEST_DIR = Path(__file__).resolve().parent
PKG_SOURCE_ROOT = TEST_DIR.parent

for path in (str(PKG_SOURCE_ROOT), str(TEST_DIR),
             str(PKG_SOURCE_ROOT.parent / 'iir_lidar_geometry')):
    if path not in sys.path:
        sys.path.insert(0, path)

# 固件侧观测夹具：test/firmware_harness 用 gcc 编译真实固件片段，
# 不依赖 ROS，也不打开任何真实串口。
FW_HARNESS_DIR = TEST_DIR / 'firmware_harness'
if str(FW_HARNESS_DIR) not in sys.path:
    sys.path.append(str(FW_HARNESS_DIR))


_ROOTS = (
    'rclpy', 'std_msgs', 'sensor_msgs', 'geometry_msgs', 'nav_msgs',
    'diagnostic_msgs', 'lifecycle_msgs', 'tf2_ros', 'builtin_interfaces',
    'rosidl', 'unique_identifier_msgs', 'action_msgs', 'std_srvs',
    'visualization_msgs',
)
_SEEDS = (
    'rclpy', 'rclpy.qos', 'rclpy.node', 'rclpy.context', 'rclpy.executors',
    'rclpy.signals', 'rclpy.timer', 'std_msgs.msg', 'sensor_msgs.msg',
    'geometry_msgs.msg', 'nav_msgs.msg', 'diagnostic_msgs.msg',
    'lifecycle_msgs.msg', 'tf2_ros',
)
_ATTRS = {
    'std_msgs.msg': ('String', 'Bool'),
    'sensor_msgs.msg': ('Range', 'LaserScan', 'PointCloud2', 'Imu'),
    'geometry_msgs.msg': ('Twist', 'TransformStamped'),
    'nav_msgs.msg': ('Odometry', 'OccupancyGrid'),
    'diagnostic_msgs.msg': ('DiagnosticArray', 'DiagnosticStatus', 'KeyValue'),
    'rclpy.qos': ('QoSProfile', 'qos_profile_sensor_data'),
}

for _seed in _SEEDS:
    try:
        importlib.import_module(_seed)
    except Exception:  # rclpy/messages unavailable (legacy ROS-free host)
        continue

_REAL_MODULES = {
    name: module for name, module in list(sys.modules.items())
    if name.split('.')[0] in _ROOTS
}
_REAL_ATTRS = {}
for _mod_name, _names in _ATTRS.items():
    _mod = sys.modules.get(_mod_name)
    if _mod is None:
        continue
    for _name in _names:
        if hasattr(_mod, _name):
            _REAL_ATTRS[(_mod_name, _name)] = getattr(_mod, _name)


@pytest.fixture(autouse=True)
def _restore_real_ros_state():
    """Restore real ROS runtime/message modules and key attributes per test.
    在每个用例前还原真实的 ROS 运行时/消息模块与关键属性。
    """
    for _name, _module in _REAL_MODULES.items():
        sys.modules[_name] = _module
    for (_mod_name, _attr), _value in _REAL_ATTRS.items():
        _mod = sys.modules.get(_mod_name)
        if _mod is not None:
            setattr(_mod, _attr, _value)
    yield
