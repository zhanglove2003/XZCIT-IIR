"""Validate the local Gateway telemetry boundary.
验证本机 Gateway 遥测边界。
"""

import io
import json
from urllib.error import URLError

import pytest

from OTA.app.settings import Settings
from OTA.app.telemetry import GatewayStateReader, TelemetryError


def snapshot():
    return {'timestamp': 100.0, 'vx_mps': 0.0, 'vz_rad_s': 0.0,
            'battery_pct': 80.0, 'nav_active': False, 'patrol_active': False,
            'dock_active': False, 'charging': False, 'sos_active': False}


def reader(data, *, now=101.0):
    return GatewayStateReader(Settings(), clock=lambda: now,
                              opener=lambda url, timeout: io.BytesIO(json.dumps(data).encode()))


def test_fresh_complete_snapshot():
    inputs = reader(snapshot())()
    assert inputs.battery_pct == 80.0
    assert inputs.vx_mps == 0.0
    assert inputs.sos_active is False


def test_disconnect_fails_closed():
    def disconnected(url, timeout):
        raise URLError('disconnected')
    with pytest.raises(TelemetryError, match='unavailable'):
        GatewayStateReader(Settings(), opener=disconnected)()


@pytest.mark.parametrize('field', list(snapshot()))
def test_missing_fields_fail_closed(field):
    data = snapshot()
    del data[field]
    with pytest.raises(TelemetryError, match=field):
        reader(data)()


@pytest.mark.parametrize('now', [102.001, 99.999, float('nan')])
def test_stale_or_future_snapshot_fails_closed(now):
    with pytest.raises(TelemetryError, match='stale or future'):
        reader(snapshot(), now=now)()


@pytest.mark.parametrize('now', [100.0, 102.0])
def test_both_age_window_boundaries_are_fresh(now):
    assert reader(snapshot(), now=now)().battery_pct == 80.0


@pytest.mark.parametrize('field', ['timestamp', 'vx_mps', 'vz_rad_s', 'battery_pct'])
@pytest.mark.parametrize('value', [True, float('nan')])
def test_invalid_numeric_fields_fail_closed(field, value):
    data = snapshot()
    data[field] = value
    with pytest.raises(TelemetryError, match=field):
        reader(data)()


@pytest.mark.parametrize('field', ['nav_active', 'patrol_active', 'dock_active', 'charging', 'sos_active'])
def test_non_boolean_fields_fail_closed(field):
    data = snapshot()
    data[field] = 0
    with pytest.raises(TelemetryError, match=field):
        reader(data)()


@pytest.mark.parametrize('value', [-0.01, 100.01])
def test_battery_outside_bounds_fails_closed(value):
    data = snapshot()
    data['battery_pct'] = value
    with pytest.raises(TelemetryError, match='battery_pct'):
        reader(data)()


@pytest.mark.parametrize('url', ['https://localhost/state', 'http://example.com/state', 'file:///tmp/state'])
def test_nonlocal_or_non_http_url_rejected(url):
    with pytest.raises(ValueError, match='local HTTP'):
        GatewayStateReader(Settings(telemetry_url=url))


@pytest.mark.parametrize('url', ['http://localhost/state', 'http://127.0.0.1/state', 'http://[::1]/state'])
def test_local_http_url_accepted(url):
    GatewayStateReader(Settings(telemetry_url=url))
