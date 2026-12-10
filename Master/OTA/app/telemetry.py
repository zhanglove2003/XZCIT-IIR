"""Read fresh machine state from the local Gateway without simulated defaults.
从本机 Gateway 读取新鲜设备状态，不使用模拟默认值。
"""

import json
import math
import time
from urllib.error import URLError
from urllib.parse import urlparse
from urllib.request import urlopen

from iir_common.ota_telemetry import is_fresh_age

from .interlocks import InterlockInputs


class TelemetryError(RuntimeError):
    """Reject unavailable or invalid machine telemetry.
    拒绝不可达或无效的设备遥测。
    """


class GatewayStateReader:
    """Validate the Gateway boundary before supplying interlock inputs.
    在提供互锁输入之前校验 Gateway 系统边界。
    """

    def __init__(self, settings, *, opener=urlopen, clock=time.time):
        endpoint = urlparse(settings.telemetry_url)
        if endpoint.scheme != 'http' or endpoint.hostname not in ('127.0.0.1', '::1', 'localhost'):
            raise ValueError('OTA telemetry must use a local HTTP Gateway')
        self.settings = settings
        self.opener = opener
        self.clock = clock

    def raw_snapshot(self):
        """Fetch one snapshot, preserving the source timestamps.
        获取一次快照，保留源时间戳。
        """
        try:
            with self.opener(self.settings.telemetry_url, timeout=1.0) as response:
                snapshot = json.load(response)
        except (URLError, OSError, ValueError) as exc:
            raise TelemetryError(f'Gateway state unavailable: {exc}') from exc
        if not isinstance(snapshot, dict):
            raise TelemetryError('Gateway state must be an object')
        return snapshot

    def __call__(self):
        snapshot = self.raw_snapshot()
        numeric = ('timestamp', 'vx_mps', 'vz_rad_s', 'battery_pct')
        boolean = ('nav_active', 'patrol_active', 'dock_active', 'charging', 'sos_active')
        for field in numeric:
            value = snapshot.get(field)
            if type(value) not in (int, float) or not math.isfinite(value):
                raise TelemetryError(f'invalid telemetry field: {field}')
        for field in boolean:
            if type(snapshot.get(field)) is not bool:
                raise TelemetryError(f'invalid telemetry field: {field}')
        age = self.clock() - snapshot['timestamp']
        if not is_fresh_age(age):
            raise TelemetryError(f'telemetry stale or future-dated: age={age}')
        if not 0 <= snapshot['battery_pct'] <= 100:
            raise TelemetryError('battery_pct outside 0..100')
        return InterlockInputs(
            **{field: snapshot[field] for field in (*numeric[1:], *boolean)},
            target_mcu=self.settings.target_mcu,
            chassis_type=self.settings.chassis_type, host_arch=self.settings.host_arch)
