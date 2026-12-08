"""现役传感器诊断解析的纯逻辑测试（自 web_node 剥离）。

迁自遗留 ``TestWebDecodesRealType``，改为导入现役 ``opi_robot.sensors``，
覆盖 ``DiagnosticStatus.level`` 字节解码，避免剥离后无测试覆盖。
"""
from types import SimpleNamespace

from opi_robot import diagnostic_level as DL
from opi_robot import sensors as S


def _diag(level):
    status = SimpleNamespace(name='lidar', level=level, message='', values=[])
    return SimpleNamespace(status=[status])


def test_parse_bytes_level():
    for lv in (0, 1, 2, 3):
        d = S.parse_diagnostic(_diag(DL.encode_level(lv)))
        assert d['level'] == lv


def test_level_to_state_handles_none():
    assert S.level_to_state(None) == 'unknown'


def test_parse_missing_returns_none():
    assert S.parse_diagnostic(None) is None