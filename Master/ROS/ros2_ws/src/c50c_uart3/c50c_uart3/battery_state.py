"""Battery pack voltage to state-of-charge conversion and freshness gate.
电池组电压到电量百分比换算与新鲜度门控。

Calibration source: the 2026-11-20 field calibration recorded in
``opi_robot.web_node.console_views``: 6S lithium-ion pack, 21.0 V empty
(3.5 V/cell) and 24.5 V full. The percentage is a linear gauge estimate,
not a coulomb-counted measurement; loaded packs sag under current.
标定来源：``opi_robot.web_node.console_views`` 中记录的 2026-11-20 现场标定：
6S 锂离子电池组，21.0 V 空电（3.5 V/串）、24.5 V 满电。百分比是线性仪表
估计，不是库仑计量；带载时电池电压会因电流产生瞬时压降。

Fail-closed rule: missing, non-finite, non-positive or stale voltage yields
``None``. Callers must not publish a BatteryState in that case.
失败关闭规则：电压缺失、非有限、非正或过期时返回 ``None``。调用方此时
不得发布 BatteryState。
"""
from __future__ import annotations

import math
import time

# Cutoff voltage aligned with STM32 IIR_SAFETY_DEFAULT_UNDERVOLT_MV (20.5 V);
# 23.5 V full == 100% (22.4 V nominal / 25.4 V charge nameplate).
# 停用电压对齐 STM32 欠压保护线（20.5 V）；满电标注 23.5 V == 100%（铭牌标准放电 22.4 V / 充电 25.4 V）。
DEFAULT_EMPTY_V = 20.5
DEFAULT_FULL_V = 23.5
DEFAULT_STALE_S = 2.0


def percent_from_voltage(voltage_v, empty_v=DEFAULT_EMPTY_V,
                         full_v=DEFAULT_FULL_V):
    """Return 0..100 percent for a pack voltage, or None when invalid.
    返回电池组电压对应的 0..100 百分比；输入非法时返回 None。
    """
    try:
        voltage = float(voltage_v)
        empty = float(empty_v)
        full = float(full_v)
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(value) for value in (voltage, empty, full)):
        return None
    if empty < 0.0 or full <= empty or voltage <= 0.0:
        return None
    # A reading below 70% of the empty voltage is a sensor/wiring fault, not
    # a deeply discharged pack; fail closed instead of publishing a fake 0%.
    # 低于空电电压 70% 的读数属于传感器/接线故障，不是深度放电；失败关闭，
    # 不发布虚假的 0%。
    if voltage < empty * 0.7:
        return None
    percent = (voltage - empty) / (full - empty) * 100.0
    return round(max(0.0, min(100.0, percent)), 1)


class BatteryStateSampler:
    """Track the last valid pack voltage and expire it after ``stale_s``.
    跟踪最近一次有效电池电压，并在 ``stale_s`` 后使其过期。

    The sampler never falls back to a simulated or cached percentage once the
    source goes stale. ``sample()`` returns ``None`` so the ROS publisher can
    stay silent and let the Gateway fail closed after its own 2 s window.
    数据源过期后，采样器绝不回退到模拟值或旧百分比。``sample()`` 返回
    ``None``，ROS 发布器保持静默，由 Gateway 在自己的 2 秒窗口后失败关闭。
    """

    def __init__(self, empty_v=DEFAULT_EMPTY_V, full_v=DEFAULT_FULL_V,
                 stale_s=DEFAULT_STALE_S, clock=time.monotonic):
        self.empty_v = float(empty_v)
        self.full_v = float(full_v)
        self.stale_s = float(stale_s)
        self._clock = clock
        self._percent = None
        self._voltage_v = None
        self._stamp = None

    def on_voltage_mv(self, voltage_mv, now=None):
        """Record one chassis voltage sample in millivolts.
        记录一帧底盘电压采样（单位 mV）。
        """
        at = self._clock() if now is None else float(now)
        try:
            voltage_v = float(voltage_mv) / 1000.0
        except (TypeError, ValueError):
            self._invalidate()
            return
        percent = percent_from_voltage(voltage_v, self.empty_v, self.full_v)
        if percent is None or not math.isfinite(at):
            self._invalidate()
            return
        self._percent = percent
        self._voltage_v = voltage_v
        self._stamp = at

    def sample(self, now=None):
        """Return a fresh ``{"voltage_v", "percent"}`` dict or None.
        返回新鲜的 ``{"voltage_v", "percent"}`` 字典，否则返回 None。
        """
        if self._stamp is None:
            return None
        at = self._clock() if now is None else float(now)
        age = at - self._stamp
        if not math.isfinite(age) or age < 0.0 or age > self.stale_s:
            self._invalidate()
            return None
        return {'voltage_v': self._voltage_v, 'percent': self._percent}

    def _invalidate(self):
        self._percent = None
        self._voltage_v = None
        self._stamp = None
