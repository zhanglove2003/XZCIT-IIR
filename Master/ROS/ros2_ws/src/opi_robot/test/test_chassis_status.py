"""底盘只读状态的纯逻辑测试：里程积分、移动角区、诊断载荷、里程落盘续接。

真正的 ROS 节点需要串口与 rclpy，不在这里覆盖；这里只保证"给定一帧
状态，算出来的数和文案是对的"。

原 `console_views` 的 boot/task/battery 页面视图测试属于遗留 Web，已随
`Master/Web` 与 `opi_robot/web_node` 一并退役；本文件保留现役
`opi_robot.chassis_status` 的全部测试。
"""
from types import SimpleNamespace

import pytest

from opi_robot import chassis_status as CS


def _frame(vx=0, vy=0, wz=0, volt=12100, stop=0):
    return SimpleNamespace(
        chassis_velocity_mm_s=(vx, vy),
        chassis_yaw_rate_mrad_s=wz,
        voltage_mv=volt,
        stop_flag=stop,
    )


# ---- 里程 ----

def test_mileage_first_frame_does_not_count():
    m = CS.MileageIntegrator()
    m.update(500, 10.0)
    assert m.trip() == 0.0


def test_mileage_integrates_trapezoid():
    """20 Hz 下 500 mm/s 走 1 秒 = 0.5 m。"""
    m = CS.MileageIntegrator()
    for i in range(21):
        m.update(500, 10.0 + i * 0.05)
    assert m.trip() == pytest.approx(0.5)


def test_mileage_counts_reverse_as_distance():
    """倒车也增加里程，里程不是位移。"""
    m = CS.MileageIntegrator()
    for i in range(21):
        m.update(-400, 10.0 + i * 0.05)
    assert m.trip() == pytest.approx(0.4)


def test_mileage_skips_long_gap():
    """断流超过 max_step 的那一段不积分，避免凭空跑出几公里。"""
    m = CS.MileageIntegrator(max_step_s=0.5)
    m.update(1000, 10.0)
    m.update(1000, 60.0)
    assert m.trip() == 0.0


def test_mileage_reset_zeroes_trip():
    m = CS.MileageIntegrator()
    for i in range(11):
        m.update(1000, 1.0 + i * 0.05)
    assert m.trip() > 0
    m.reset()
    assert m.trip() == 0.0


# ---- 移动角区 ----

def _circle(r=3.0, n=360):
    return [r] * n


def test_detector_first_scan_has_no_moving():
    det = CS.MovingDetector()
    assert det.feed(_circle(), 0.1, 12.0) == []


def test_detector_static_scene_stays_empty():
    """墙不动就不该报移动：这是"点为什么一直动"的根因。"""
    det = CS.MovingDetector()
    det.feed(_circle(), 0.1, 12.0)
    for _ in range(5):
        assert det.feed(_circle(), 0.1, 12.0) == []


def test_detector_flags_changed_sector():
    det = CS.MovingDetector(bins=120, threshold_m=0.3)
    base = _circle()
    det.feed(base, 0.1, 12.0)
    moved = list(base)
    # 90 度附近（第 90 个点）向前挪 1 m：3 度宽的那一格必须被标出来
    for i in range(88, 93):
        moved[i] = 2.0
    bins = det.feed(moved, 0.1, 12.0)
    # 每格 3 度；点 88..92 落在第 29、30 格，两格都变了
    assert bins == [29, 30]


def test_detector_ignores_invalid_ranges():
    det = CS.MovingDetector()
    det.feed([float('nan')] * 360, 0.1, 12.0)
    assert det.feed(_circle(), 0.1, 12.0) == []


# ---- 诊断载荷 ----

def test_diagnostics_without_frame_is_not_fake_data():
    level, message, values = CS.build_diagnostics(None, 0.0, 0.0)
    keys = dict(values)
    assert keys['state'] == 'unknown'
    assert 'voltage_mv' not in keys
    assert 'vx_mm_s' not in keys
    assert level == 2
    assert message


def test_diagnostics_stale_reason_sets_error_level():
    level, message, values = CS.build_diagnostics(
        None, 1.5, 0.0, stale_reason='底盘状态帧已过期 3.0s')
    assert level == 3
    assert '过期' in message
    assert dict(values)['state'] == 'stale'


def test_diagnostics_keys_match_console_parser():
    """网页 chassis.py 读的是这几个键名，名字对不上就永远显示无数据。"""
    level, message, values = CS.build_diagnostics(
        _frame(vx=420, wz=30, volt=12050), 12.3, 0.42, age_s=0.05, hz=20.0)
    keys = dict(values)
    assert level == 0
    assert int(keys['voltage_mv']) == 12050
    assert int(keys['vx_mm_s']) == 420
    assert int(keys['yaw_rate_mrad_s']) == 30
    assert keys['stop_flag'] == '0'
    assert float(keys['mileage_m']) == pytest.approx(12.3)
    assert '0.42' in message


def test_diagnostics_stop_flag_marks_warning():
    level, message, _ = CS.build_diagnostics(_frame(stop=1), 0.0, 0.0)
    assert level == 1
    assert '失能' in message


# ---- 里程落盘续接 ----

def test_trip_store_saves_and_loads(tmp_path):
    path = str(tmp_path / 'trip')
    store = CS.TripStore(path, wall_now=lambda: 1000.0)
    m = CS.MileageIntegrator()
    m.distance_m = 12.5
    m.speed_m_s = 0.0
    store.save(m)

    m2 = CS.MileageIntegrator()
    saved = CS.TripStore(path, wall_now=lambda: 1060.0).load(m2)
    assert saved == pytest.approx(12.5)
    assert m2.trip() == pytest.approx(12.5)   # 停车时停机，里程不增长


def test_trip_store_adds_distance_while_powered_off(tmp_path):
    """停机前还在跑：补上停机这段按最后车速估算的里程，并标明是估算。"""
    path = str(tmp_path / 'trip')
    m = CS.MileageIntegrator()
    m.distance_m = 10.0
    m.speed_m_s = 0.5
    CS.TripStore(path, wall_now=lambda: 2000.0).save(m)

    m2 = CS.MileageIntegrator()
    m2.speed_m_s = 0.5        # 存档里的车速跟着一起落地，读回时用它补停机里程
    CS.TripStore(path, wall_now=lambda: 2004.0).load(m2)
    assert m2.trip() == pytest.approx(12.0)


def test_trip_store_missing_file_keeps_zero(tmp_path):
    m = CS.MileageIntegrator()
    assert CS.TripStore(str(tmp_path / 'none')).load(m) is None
    assert m.trip() == 0.0


def test_trip_store_ignores_future_timestamp(tmp_path):
    """存档时间是"未来"（改过表）：不补负数里程。"""
    path = str(tmp_path / 'trip')
    with open(path, 'w') as fh:
        fh.write('5.0 9999.0\n')
    m = CS.MileageIntegrator()
    m.speed_m_s = 1.0
    CS.TripStore(path, wall_now=lambda: 1000.0).load(m)
    assert m.trip() == pytest.approx(5.0)