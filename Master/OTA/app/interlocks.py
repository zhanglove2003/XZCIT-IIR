"""OTA pre-flight checks and the public version verification entry.
OTA 预检与对外展示的版本验证条目。

The checker is deliberately pure and injectable; ROS/Gateway adapters only
supply the current values.
校验器保持纯逻辑与可注入；ROS/Gateway 适配层只提供当前状态值。
"""

from __future__ import annotations

from dataclasses import dataclass

from .models import InterlockStatus


@dataclass
class InterlockInputs:
    """Current machine state used by the five interlocks.
    五重互锁使用的当前设备状态。
    """

    vx_mps: float = 0.0
    vz_rad_s: float = 0.0
    nav_active: bool = False
    patrol_active: bool = False
    dock_active: bool = False
    sos_active: bool = False
    battery_pct: float = 100.0
    charging: bool = False
    target_mcu: str = ''
    chassis_type: str = ''
    host_arch: str = ''
    manifest_target: dict | None = None


def evaluate_vehicle_interlocks(inputs: InterlockInputs) -> list[InterlockStatus]:
    """Evaluate the vehicle conditions shared by updates and rollbacks.
    评估安装和回滚共用的车辆状态互锁。
    """
    lock1 = abs(inputs.vx_mps) < 0.01 and abs(inputs.vz_rad_s) < 0.02 \
        and not inputs.nav_active and not inputs.patrol_active and not inputs.dock_active
    lock2 = not inputs.sos_active
    lock3 = inputs.battery_pct >= 30.0 or inputs.charging
    return [
        InterlockStatus(
            lock_id='LOCK-1', name='stationary',
            passed=lock1,
            detail='vehicle must be stationary and outside navigation/patrol' if not lock1 else 'stationary'),
        InterlockStatus(
            lock_id='LOCK-2', name='safety_state',
            passed=lock2,
            detail='SOS is active' if not lock2 else 'no active SOS'),
        InterlockStatus(
            lock_id='LOCK-3', name='battery',
            passed=lock3,
            detail=f'battery={inputs.battery_pct:.1f}% charging={inputs.charging}' if not lock3 else 'battery/charging sufficient'),
    ]


def evaluate_interlocks(inputs: InterlockInputs) -> list[InterlockStatus]:
    """Evaluate pre-flight checks and show that version echo is checked after flashing.
    执行预检，并标注版本回显在刷写后校验。
    """
    target = inputs.manifest_target or {}
    expected = {
        'mcu': inputs.target_mcu,
        'chassis_type': inputs.chassis_type,
        'host_arch': inputs.host_arch,
    }
    manifest_match = all(
        target.get(key) == value for key, value in expected.items()
    ) and all(expected.values())
    return [
        *evaluate_vehicle_interlocks(inputs),
        InterlockStatus(
            lock_id='LOCK-4', name='manifest_target',
            passed=manifest_match,
            detail='manifest target mismatch' if not manifest_match else 'manifest target matches'),
        InterlockStatus(
            lock_id='LOCK-5', name='version_echo',
            passed=True,
            detail='checked after flashing'),
    ]


def all_passed(statuses: list[InterlockStatus]) -> bool:
    """Return True only when every interlock is green.
    仅当所有互锁均为绿灯时返回 True。
    """
    return bool(statuses) and all(item.passed for item in statuses)


__all__ = ['InterlockInputs', 'all_passed', 'evaluate_interlocks', 'evaluate_vehicle_interlocks']
