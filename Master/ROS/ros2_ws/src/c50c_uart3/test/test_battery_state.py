"""Battery voltage conversion and 2 s freshness gate tests (no ROS required).
电池电压换算与 2 秒新鲜度门控测试（无需 ROS）。
"""
import math
from pathlib import Path

import pytest

from c50c_uart3.battery_state import (
    DEFAULT_EMPTY_V,
    DEFAULT_FULL_V,
    BatteryStateSampler,
    percent_from_voltage,
)


def test_default_span_matches_opi_robot_field_calibration():
    """The publisher default span matches the calibrated 20.5 V empty / 23.5 V full span.
    发布端默认区间与实车标定一致：20.5 V 空、23.5 V 满。
    """
    assert (DEFAULT_EMPTY_V, DEFAULT_FULL_V) == (20.5, 23.5)


def test_launch_exposes_configurable_voltage_span_and_period():
    """The launch file must keep the calibrated span configurable at runtime.
    启动文件必须保留运行期可配置的标定电压区间与发布周期。
    """
    launch = Path(__file__).resolve().parents[1] / 'launch' / 'c50c_uart3.launch.py'
    source = launch.read_text(encoding='utf-8')
    assert "DeclareLaunchArgument('battery_empty_v', default_value='20.5'" in source
    assert "DeclareLaunchArgument('battery_full_v', default_value='23.5'" in source
    assert ("DeclareLaunchArgument('battery_publish_period_s', "
            "default_value='1.0'") in source


def test_percent_maps_calibrated_endpoints_and_midpoint():
    assert percent_from_voltage(21.0, 21.0, 24.5) == 0.0
    assert percent_from_voltage(24.5, 21.0, 24.5) == 100.0
    assert percent_from_voltage(22.75, 21.0, 24.5) == 50.0


def test_percent_clamps_outside_calibrated_span():
    assert percent_from_voltage(20.0, 21.0, 24.5) == 0.0
    assert percent_from_voltage(26.0, 21.0, 24.5) == 100.0


@pytest.mark.parametrize('voltage', [None, 'not-a-voltage', float('nan'),
                                     float('inf'), 0.0, -1.0, 12.6])
def test_percent_rejects_missing_or_invalid_voltage(voltage):
    assert percent_from_voltage(voltage, 21.0, 24.5) is None


@pytest.mark.parametrize('empty,full', [(24.5, 21.0), (21.0, 21.0),
                                        (-1.0, 24.5), (21.0, float('nan'))])
def test_percent_rejects_invalid_calibration(empty, full):
    assert percent_from_voltage(24.0, empty, full) is None


def test_sampler_returns_fresh_sample_then_expires_after_two_seconds():
    now = [10.0]
    sampler = BatteryStateSampler(21.0, 24.5, stale_s=2.0, clock=lambda: now[0])
    sampler.on_voltage_mv(24500)
    assert sampler.sample() == {'voltage_v': 24.5, 'percent': 100.0}
    now[0] = 12.0
    assert sampler.sample() is not None
    now[0] = 12.01
    assert sampler.sample() is None


def test_sampler_invalidates_immediately_on_zero_or_bad_voltage():
    now = [1.0]
    sampler = BatteryStateSampler(clock=lambda: now[0])
    sampler.on_voltage_mv(24500)
    assert sampler.sample() is not None
    sampler.on_voltage_mv(0)
    assert sampler.sample() is None
    sampler.on_voltage_mv(24500)
    assert sampler.sample() is not None
    sampler.on_voltage_mv(float('nan'))
    assert sampler.sample() is None


def test_sampler_rejects_future_timestamp():
    sampler = BatteryStateSampler(clock=lambda: 10.0)
    sampler.on_voltage_mv(24000, now=11.0)
    assert sampler.sample(now=10.0) is None
