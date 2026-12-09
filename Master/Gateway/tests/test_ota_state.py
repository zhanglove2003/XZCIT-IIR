import time
import json
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from Gateway.app.ota_state import StateCollector
from Gateway.app.main import create_app
from Gateway.app.settings import Settings
from Gateway.app.backends import FakeCaptureBackend


def test_collector_rejects_missing_and_stale_sources():
    collector = StateCollector()
    assert collector.snapshot() is None
    now = time.time()
    collector.update('motion', {'vx_mps': 0.0, 'vz_rad_s': 0.0, 'sos_active': False}, now - 3)
    assert collector.snapshot() is None


def test_complete_state_and_loopback_only(tmp_path):
    collector = StateCollector()
    now = time.time()
    collector.update('motion', {'vx_mps': 0.0, 'vz_rad_s': 0.0, 'sos_active': False}, now)
    collector.update('battery', {'battery_pct': 75.0}, now)
    collector.update('dock', {'charging': False}, now)
    collector.update('patrol', {'nav_active': False, 'patrol_active': False}, now)
    collector.update('charging', {'dock_active': False}, now)
    collector.update('version', {'fw_version': '1.2.3'}, now)
    collector.update('nav_heartbeat', {'nav_heartbeat_active': False}, now)
    assert collector.snapshot()['fw_version_timestamp'] == now
    settings = Settings(backend='fake', media_dir=tmp_path / 'media', history_file=tmp_path / 'history')
    app = create_app(settings, backend_factory=lambda s, h: FakeCaptureBackend(s, h), ota_state_factory=lambda: collector)
    with TestClient(app, client=('127.0.0.1', 1234)) as client:
        assert client.get('/internal/ota/state').status_code == 200
    with TestClient(app, client=('192.0.2.1', 1234)) as client:
        assert client.get('/internal/ota/state').status_code == 403


def test_motion_message_is_collected_from_chassis_diagnostics():
    collector = StateCollector()
    stamp = time.time()
    values = [SimpleNamespace(key=key, value=value) for key, value in {
        'vx_mm_s': '100', 'yaw_rate_mrad_s': '200', 'stop_flag': '2',
    }.items()]
    msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=int(stamp), nanosec=int((stamp % 1) * 1e9))),
                          status=[SimpleNamespace(name='chassis', hardware_id='c50c_uart3', values=values)])
    collector.on_diagnostics(msg)
    assert collector._sources['motion'][1]['sos_active'] is True
    assert collector._sources['motion'][1]['vx_mps'] == 0.1


def test_ros_callbacks_require_complete_fresh_real_messages():
    collector = StateCollector()
    now = time.time()
    stamp = SimpleNamespace(sec=int(now), nanosec=int((now % 1) * 1e9))
    collector.on_diagnostics(SimpleNamespace(header=SimpleNamespace(stamp=stamp), status=[
        SimpleNamespace(name='chassis', hardware_id='c50c_uart3', values=[
            SimpleNamespace(key='vx_mm_s', value='0'), SimpleNamespace(key='yaw_rate_mrad_s', value='0'),
            SimpleNamespace(key='stop_flag', value='0')])]))
    collector.on_battery(SimpleNamespace(header=SimpleNamespace(stamp=stamp), percentage=0.7))
    collector.on_dock(SimpleNamespace(name='chassis_dock', hardware_id='c50c_uart3', values=[
        SimpleNamespace(key='charging', value='false'), SimpleNamespace(key='timestamp', value=str(now))]))
    collector.on_patrol(SimpleNamespace(data=json.dumps({'ota_valid': True, 'ota_timestamp': now,
        'status': 'idle', 'nav': {'client': True, 'state': 'idle'}})))
    collector.on_charging(SimpleNamespace(data=json.dumps({'timestamp': now, 'state': 'idle'})))
    collector.on_version(SimpleNamespace(data=json.dumps({'timestamp': now, 'version': '1.2.3'})))
    collector.on_nav_heartbeat(SimpleNamespace(data=json.dumps({'state': 'IDLE', 'timestamp': now})))
    collector.on_nav_status('nav_to', SimpleNamespace(status_list=[]))
    collector.on_nav_status('nav_through', SimpleNamespace(status_list=[]))
    assert collector.snapshot()['battery_pct'] == 70
    collector.on_patrol(SimpleNamespace(data=json.dumps({'ota_valid': False})))
    assert collector.snapshot() is None
    collector.on_patrol(SimpleNamespace(data=json.dumps({'ota_valid': True, 'ota_timestamp': now - 3,
        'status': 'idle', 'nav': {'client': True, 'state': 'idle'}})))
    assert collector.snapshot() is None


def _complete_collector(now):
    collector = StateCollector()
    collector.update('motion', {'vx_mps': 0.0, 'vz_rad_s': 0.0, 'sos_active': False}, now)
    collector.update('battery', {'battery_pct': 75.0}, now)
    collector.update('dock', {'charging': False}, now)
    collector.update('patrol', {'nav_active': False, 'patrol_active': False}, now)
    collector.update('charging', {'dock_active': False}, now)
    collector.update('version', {'fw_version': '1.2.3'}, now)
    return collector


@pytest.mark.parametrize('age,fresh', [(0, True), (2, True), (2.001, False), (-0.001, False)])
def test_required_and_optional_ota_sources_use_the_same_age_window(monkeypatch, age, fresh):
    now = 100.0
    monkeypatch.setattr('Gateway.app.ota_state.time.time', lambda: now)
    collector = _complete_collector(now)
    collector.update('nav_heartbeat', {'nav_heartbeat_active': False}, now)
    collector.update('nav_to', {'nav_to_active': True}, now - age)
    assert collector.snapshot()['nav_active'] is fresh

    collector.update('battery', {'battery_pct': 75.0}, now - age)
    snapshot = collector.snapshot()
    if fresh:
        assert snapshot['timestamp'] == now - age
    else:
        assert snapshot is None


def test_idle_nav_heartbeat_renews_state_without_action_status():
    now = time.time()
    collector = _complete_collector(now)
    collector.update('nav_heartbeat', {'nav_heartbeat_active': False}, now)
    snapshot = collector.snapshot()
    assert snapshot is not None
    assert snapshot['nav_active'] is False
    assert snapshot['nav_updated_at'] == now
    assert collector.nav_updated_at == now


def test_busy_nav_heartbeat_blocks_ota_even_if_action_status_is_stale():
    now = time.time()
    collector = _complete_collector(now)
    collector.update('nav_heartbeat', {'nav_heartbeat_active': True}, now)
    collector.update('nav_to', {'nav_to_active': False}, now - 10)
    snapshot = collector.snapshot()
    assert snapshot is not None
    assert snapshot['nav_active'] is True


def test_stale_or_invalid_nav_heartbeat_fails_closed():
    now = time.time()
    collector = _complete_collector(now)
    collector.update('nav_heartbeat', {'nav_heartbeat_active': False}, now - 2.01)
    assert collector.snapshot() is None
    collector.on_nav_heartbeat(SimpleNamespace(data=json.dumps({'state': 'RUNNING', 'timestamp': now})))
    assert 'nav_heartbeat' not in collector._sources
    collector.on_nav_heartbeat(SimpleNamespace(data=json.dumps({'state': 'IDLE'})))
    assert 'nav_heartbeat' not in collector._sources


def test_fresh_active_action_status_still_marks_busy_without_heartbeat_state():
    now = time.time()
    collector = _complete_collector(now)
    collector.update('nav_heartbeat', {'nav_heartbeat_active': False}, now)
    collector.update('nav_to', {'nav_to_active': True}, now)
    assert collector.snapshot()['nav_active'] is True


def test_stale_battery_source_returns_503_from_state_endpoint(tmp_path):
    now = time.time()
    collector = _complete_collector(now)
    collector.update('battery', {'battery_pct': 75.0}, now - 2.01)
    collector.update('nav_heartbeat', {'nav_heartbeat_active': False}, now)
    settings = Settings(backend='fake', media_dir=tmp_path / 'media',
                        history_file=tmp_path / 'history')
    app = create_app(settings, backend_factory=lambda s, h: FakeCaptureBackend(s, h),
                     ota_state_factory=lambda: collector)
    with TestClient(app, client=('127.0.0.1', 1234)) as client:
        assert client.get('/internal/ota/state').status_code == 503


def test_missing_battery_source_returns_503_from_state_endpoint(tmp_path):
    """No real battery sample must stay fail-closed with 503.
    没有真实电池采样时必须保持 503 失败关闭。
    """
    now = time.time()
    collector = _complete_collector(now)
    collector.invalidate('battery')
    collector.update('nav_heartbeat', {'nav_heartbeat_active': False}, now)
    settings = Settings(backend='fake', media_dir=tmp_path / 'media',
                        history_file=tmp_path / 'history')
    app = create_app(settings, backend_factory=lambda s, h: FakeCaptureBackend(s, h),
                     ota_state_factory=lambda: collector)
    with TestClient(app, client=('127.0.0.1', 1234)) as client:
        assert client.get('/internal/ota/state').status_code == 503


def test_nav_heartbeat_renews_liveness_then_expires_after_two_seconds():
    """An idle relay keeps renewing nav_updated_at; a dead relay expires.
    空闲中继持续续期 nav_updated_at；中继死亡后超过两秒即过期。
    """
    now = time.time()
    collector = _complete_collector(now)
    collector.update('nav_heartbeat', {'nav_heartbeat_active': False}, now - 1.9)
    assert collector.snapshot() is not None
    collector.update('nav_heartbeat', {'nav_heartbeat_active': False}, now)
    assert collector.nav_updated_at == now
    snapshot = collector.snapshot()
    assert snapshot is not None
    assert snapshot['nav_active'] is False
    # A stale heartbeat is still a hard fail-closed condition.
    # 心跳过期仍然是严格的失败关闭条件。
    collector.update('nav_heartbeat', {'nav_heartbeat_active': False}, now - 2.01)
    assert collector.snapshot() is None


def test_nav_heartbeat_rejects_non_finite_or_missing_timestamp():
    """Only a finite Unix timestamp from the relay is accepted.
    仅接受中继发布的有限 Unix 时间戳。
    """
    collector = StateCollector()
    for payload in ({'state': 'IDLE', 'timestamp': float('nan')},
                    {'state': 'IDLE', 'timestamp': float('inf')},
                    {'state': 'IDLE'}):
        collector.on_nav_heartbeat(SimpleNamespace(data=json.dumps(payload)))
        assert 'nav_heartbeat' not in collector._sources


@pytest.mark.parametrize('fraction,pct', [(0.0, 0.0), (1.0, 100.0)])
def test_battery_percentage_boundaries_map_to_zero_and_one_hundred(fraction, pct):
    """BatteryState 0..1 maps to Gateway battery_pct 0..100.
    BatteryState 的 0..1 百分比映射为 Gateway 的 0..100。
    """
    collector = StateCollector()
    now = time.time()
    stamp = SimpleNamespace(sec=int(now), nanosec=int((now % 1) * 1e9))
    collector.on_battery(SimpleNamespace(header=SimpleNamespace(stamp=stamp),
                                        percentage=fraction))
    assert collector._sources['battery'][1]['battery_pct'] == pct


@pytest.mark.parametrize('percentage', [None, 'bad', float('nan'), -0.01, 1.01])
def test_invalid_battery_percentage_is_discarded(percentage):
    collector = StateCollector()
    stamp = SimpleNamespace(sec=1, nanosec=0)
    collector.on_battery(SimpleNamespace(header=SimpleNamespace(stamp=stamp),
                                        percentage=percentage))
    assert 'battery' not in collector._sources


def test_invalid_json_values_and_action_status_fail_closed():
    collector = StateCollector()
    for callback in (collector.on_patrol, collector.on_charging, collector.on_version):
        for value in ('[]', 'null', '1', '"text"'):
            callback(SimpleNamespace(data=value))
    collector.on_nav_status('nav_to', SimpleNamespace(status_list=[SimpleNamespace(status=2)]))
    assert collector._sources['nav_to'][1]['nav_to_active'] is True
    collector.on_nav_status('nav_to', SimpleNamespace(status_list=[SimpleNamespace(status=0)]))
    assert 'nav_to' not in collector._sources


def _feed_non_charging_sources(collector, now):
    """Populate all non-charging sources with fresh valid telemetry.
    填充除回充外的所有新鲜有效遥测来源。
    """
    stamp = SimpleNamespace(sec=int(now), nanosec=int((now % 1) * 1e9))
    collector.on_diagnostics(SimpleNamespace(header=SimpleNamespace(stamp=stamp), status=[
        SimpleNamespace(name='chassis', hardware_id='c50c_uart3', values=[
            SimpleNamespace(key='vx_mm_s', value='0'),
            SimpleNamespace(key='yaw_rate_mrad_s', value='0'),
            SimpleNamespace(key='stop_flag', value='0')])]))
    collector.on_battery(SimpleNamespace(header=SimpleNamespace(stamp=stamp), percentage=0.8))
    collector.on_patrol(SimpleNamespace(data=json.dumps({'ota_valid': True, 'ota_timestamp': now,
        'status': 'idle', 'nav': {'client': True, 'state': 'idle'}})))
    collector.on_version(SimpleNamespace(data=json.dumps({'timestamp': now, 'version': '1.0.0'})))
    collector.on_nav_heartbeat(SimpleNamespace(data=json.dumps({'state': 'IDLE', 'timestamp': now})))


def test_default_requires_charging_status_returns_503_when_missing(tmp_path):
    """Default require_charging_status=True fails closed without /charging/status.
    默认 require_charging_status=True 在缺失 /charging/status 时返回 503。
    """
    now = time.time()
    collector = StateCollector()
    _feed_non_charging_sources(collector, now)
    collector.on_dock(SimpleNamespace(name='chassis_dock', hardware_id='c50c_uart3', values=[
        SimpleNamespace(key='charging', value='false'),
        SimpleNamespace(key='allow_recharge', value='false'),
        SimpleNamespace(key='timestamp', value=str(now))]))
    assert collector.snapshot() is None
    settings = Settings(backend='fake', media_dir=tmp_path / 'media',
                        history_file=tmp_path / 'history')
    app = create_app(settings, backend_factory=lambda s, h: FakeCaptureBackend(s, h),
                     ota_state_factory=lambda: collector)
    with TestClient(app, client=('127.0.0.1', 1234)) as client:
        assert client.get('/internal/ota/state').status_code == 503


@pytest.mark.parametrize('allow_value,expected_dock', [('false', False), ('true', True)])
def test_optional_charging_mode_uses_firmware_allow_recharge(tmp_path, allow_value, expected_dock):
    """When autonomous charging is disabled, firmware allow_recharge drives dock_active.
    禁用自主回充协调器时，固件 allow_recharge 驱动 dock_active 判定。
    """
    now = time.time()
    collector = StateCollector(require_charging_status=False)
    _feed_non_charging_sources(collector, now)
    collector.on_dock(SimpleNamespace(name='chassis_dock', hardware_id='c50c_uart3', values=[
        SimpleNamespace(key='charging', value='false'),
        SimpleNamespace(key='allow_recharge', value=allow_value),
        SimpleNamespace(key='timestamp', value=str(now))]))
    settings = Settings(backend='fake', media_dir=tmp_path / 'media',
                        history_file=tmp_path / 'history',
                        require_charging_status=False)
    app = create_app(settings, backend_factory=lambda s, h: FakeCaptureBackend(s, h),
                     ota_state_factory=lambda: collector)
    with TestClient(app, client=('127.0.0.1', 1234)) as client:
        resp = client.get('/internal/ota/state')
        assert resp.status_code == 200
        assert resp.json()['dock_active'] is expected_dock


def test_optional_charging_mode_requires_valid_allow_recharge(tmp_path):
    """Missing or invalid allow_recharge in optional mode must fail closed with 503.
    可选模式下缺失或非法的 allow_recharge 必须返回 503 失败关闭。
    """
    now = time.time()
    collector = StateCollector(require_charging_status=False)
    _feed_non_charging_sources(collector, now)
    collector.on_dock(SimpleNamespace(name='chassis_dock', hardware_id='c50c_uart3', values=[
        SimpleNamespace(key='charging', value='false'),
        SimpleNamespace(key='timestamp', value=str(now))]))
    assert collector.snapshot() is None

    collector.on_dock(SimpleNamespace(name='chassis_dock', hardware_id='c50c_uart3', values=[
        SimpleNamespace(key='charging', value='false'),
        SimpleNamespace(key='allow_recharge', value='invalid'),
        SimpleNamespace(key='timestamp', value=str(now))]))
    assert 'dock' not in collector._sources
    settings = Settings(backend='fake', media_dir=tmp_path / 'media',
                        history_file=tmp_path / 'history',
                        require_charging_status=False)
    app = create_app(settings, backend_factory=lambda s, h: FakeCaptureBackend(s, h),
                     ota_state_factory=lambda: collector)
    with TestClient(app, client=('127.0.0.1', 1234)) as client:
        assert client.get('/internal/ota/state').status_code == 503


def test_optional_charging_mode_honors_seen_coordinator_and_expires_fail_closed():
    """Once /charging/status is seen, active state blocks and stale state fails closed.
    一旦观测到 /charging/status，非空闲态会拦截且过期后必须失败关闭。
    """
    now = time.time()
    collector = StateCollector(require_charging_status=False)
    _feed_non_charging_sources(collector, now)
    collector.on_dock(SimpleNamespace(name='chassis_dock', hardware_id='c50c_uart3', values=[
        SimpleNamespace(key='charging', value='false'),
        SimpleNamespace(key='allow_recharge', value='false'),
        SimpleNamespace(key='timestamp', value=str(now))]))
    collector.on_charging(SimpleNamespace(data=json.dumps({'timestamp': now, 'state': 'docking'})))
    snap = collector.snapshot()
    assert snap is not None
    assert snap['dock_active'] is True

    # Stale coordinator state must now yield None (503) rather than dropping requirement.
    # 回充协调器状态过期后必须返回 None（503），不得回退忽略。
    collector.on_charging(SimpleNamespace(data=json.dumps({'timestamp': now - 2.5, 'state': 'idle'})))
    assert collector.snapshot() is None


def test_settings_from_env_parses_require_charging_status(monkeypatch):
    """Settings.from_env defaults require_charging_status to True (fail closed).
    Settings.from_env 默认将 require_charging_status 设为 True（失败关闭）。
    """
    monkeypatch.delenv('OPI_GATEWAY_REQUIRE_CHARGING_STATUS', raising=False)
    assert Settings.from_env().require_charging_status is True
    for falsy in ('false', 'FALSE', '0', 'no'):
        monkeypatch.setenv('OPI_GATEWAY_REQUIRE_CHARGING_STATUS', falsy)
        assert Settings.from_env().require_charging_status is False
    for truthy in ('true', '1', 'yes', 'unexpected'):
        monkeypatch.setenv('OPI_GATEWAY_REQUIRE_CHARGING_STATUS', truthy)
        assert Settings.from_env().require_charging_status is True


def test_bridge_shim_preserves_ota_timestamp_and_reports_nav_ready(monkeypatch):
    """Verify BridgeShim forwards ota_timestamp verbatim and reflects action readiness.
    验证 BridgeShim 原样透传 ota_timestamp 并上报动作服务端就绪态。
    """
    import importlib.util
    import sys
    import types
    from pathlib import Path

    class FakeQoS:
        def __init__(self, depth=10):
            self.depth = depth
            self.reliability = None
            self.history = None
            self.durability = None

    class FakePub:
        def __init__(self, topic):
            self.topic = topic
            self.messages = []

        def publish(self, msg):
            self.messages.append(msg)

    class FakeNode:
        def __init__(self, name):
            self.name = name
            self.pubs = {}

        def create_publisher(self, _msg_type, topic, _qos):
            pub = FakePub(topic)
            self.pubs[topic] = pub
            return pub

        def create_subscription(self, *_args, **_kwargs):
            return None

        def create_timer(self, *_args, **_kwargs):
            return None

        def create_client(self, *_args, **_kwargs):
            return None

        def get_publishers_info_by_topic(self, _topic):
            return []

    class FakeActionClient:
        ready = False

        def __init__(self, _node, _action_type, _name):
            pass

        def server_is_ready(self):
            return self.ready

    class FakeMsg:
        def __init__(self, **kwargs):
            for k, v in kwargs.items():
                setattr(self, k, v)

    rclpy_mod = types.ModuleType('rclpy')
    rclpy_action = types.ModuleType('rclpy.action')
    rclpy_action.ActionClient = FakeActionClient
    rclpy_node = types.ModuleType('rclpy.node')
    rclpy_node.Node = FakeNode
    rclpy_qos = types.ModuleType('rclpy.qos')
    rclpy_qos.QoSProfile = FakeQoS
    rclpy_qos.ReliabilityPolicy = SimpleNamespace(BEST_EFFORT='BE', RELIABLE='REL')
    rclpy_qos.HistoryPolicy = SimpleNamespace(KEEP_LAST='KL')
    rclpy_qos.DurabilityPolicy = SimpleNamespace(VOLATILE='VOL', TRANSIENT_LOCAL='TL')
    # Allow `from rclpy import qos` used inside opi_robot.qos.
    # 允许 opi_robot.qos 内部使用的 `from rclpy import qos`。
    rclpy_mod.qos = rclpy_qos

    diag_msg = types.ModuleType('diagnostic_msgs.msg')
    diag_msg.DiagnosticArray = FakeMsg
    # Placeholder for the status class imported by the bridge shim.
    # 为 bridge shim 导入的状态类提供占位。
    diag_msg.DiagnosticStatus = FakeMsg
    geom_msg = types.ModuleType('geometry_msgs.msg')
    geom_msg.PoseStamped = FakeMsg
    geom_msg.PoseWithCovarianceStamped = FakeMsg
    geom_msg.Twist = FakeMsg
    sensor_msg = types.ModuleType('sensor_msgs.msg')
    sensor_msg.CompressedImage = FakeMsg
    sensor_msg.Imu = FakeMsg
    sensor_msg.LaserScan = FakeMsg
    std_msg = types.ModuleType('std_msgs.msg')
    std_msg.Bool = FakeMsg
    std_msg.String = FakeMsg
    nav2_action = types.ModuleType('nav2_msgs.action')
    nav2_action.NavigateToPose = object

    stubs = {
        'rclpy': rclpy_mod,
        'rclpy.action': rclpy_action,
        'rclpy.node': rclpy_node,
        'rclpy.qos': rclpy_qos,
        'diagnostic_msgs': types.ModuleType('diagnostic_msgs'),
        'diagnostic_msgs.msg': diag_msg,
        'geometry_msgs': types.ModuleType('geometry_msgs'),
        'geometry_msgs.msg': geom_msg,
        'sensor_msgs': types.ModuleType('sensor_msgs'),
        'sensor_msgs.msg': sensor_msg,
        'std_msgs': types.ModuleType('std_msgs'),
        'std_msgs.msg': std_msg,
        'nav2_msgs': types.ModuleType('nav2_msgs'),
        'nav2_msgs.action': nav2_action,
    }
    for mod_name, mod_obj in stubs.items():
        monkeypatch.setitem(sys.modules, mod_name, mod_obj)

    # Make opi_robot.qos importable for the shim's shared QoS import.
    # 使垫片共享的 QoS 导入所需的 opi_robot.qos 可被导入。
    opi_src = Path(__file__).resolve().parents[2] / 'ROS' / 'ros2_ws' / 'src' / 'opi_robot'
    if str(opi_src) not in sys.path:
        sys.path.insert(0, str(opi_src))
    shim_path = Path(__file__).resolve().parents[2] / 'Web-Next' / 'deploy' / 'ros_bridge_shim.py'
    spec = importlib.util.spec_from_file_location('test_ros_bridge_shim', shim_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    shim = mod.BridgeShim('http://127.0.0.1:8088', 'tok')
    assert shim.nav_action_ready() is False
    assert shim.hello_frame()['nav_ready'] is False
    FakeActionClient.ready = True
    assert shim.nav_action_ready() is True
    assert shim.hello_frame()['topics']['nav_ready'] is True
    shim.probe_nodes()
    probe_frame = shim._frames[-1][1]
    assert probe_frame['t'] == 'probe'
    assert probe_frame['nav_ready'] is True

    hub_stamp = 1795680000.125
    shim.dispatch_command({
        'c': 'patrol_status',
        'frame': {
            't': 'patrol_status',
            'ota_valid': True,
            'ota_timestamp': hub_stamp,
            'status': 'idle',
            'nav': {'client': True, 'state': 'idle'},
        },
    })
    shim._patrol_tick()
    published = shim._pub_patrol.messages
    assert len(published) == 2
    for msg in published:
        assert json.loads(msg.data)['ota_timestamp'] == hub_stamp


def _diag_msg(stamp_sec, vx_mm_s, yaw_rate_mrad_s, stop_flag=0):
    """Build a synthetic chassis DiagnosticArray message. 构造合成底盘诊断消息。"""
    from types import SimpleNamespace
    sec = int(stamp_sec)
    nanosec = int(round((stamp_sec - sec) * 1e9))
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
        status=[SimpleNamespace(
            name='chassis',
            hardware_id='c50c_uart3',
            values=[
                SimpleNamespace(key='vx_mm_s', value=str(vx_mm_s)),
                SimpleNamespace(key='yaw_rate_mrad_s', value=str(yaw_rate_mrad_s)),
                SimpleNamespace(key='stop_flag', value=str(stop_flag)),
            ],
        )],
    )


def _seed_other_sources(collector, stamp):
    """Populate fresh non-motion sources so snapshot succeeds. 填充新鲜的非运动状态源以供快照校验。"""
    collector.update('battery', {'battery_pct': 61.6}, stamp)
    collector.update('dock', {'dock_active': False, 'allow_recharge': 0}, stamp)
    collector.update('patrol', {'nav_active': False}, stamp)
    collector.update('version', {'fw_version': '1.0.1'}, stamp)
    collector.update('nav_heartbeat', {'nav_heartbeat_active': False}, stamp)


def test_diagnostics_smooths_symmetric_hall_chatter_at_rest():
    """Symmetric +-1 Hall-edge chatter averages within LOCK-1 stationary limits. 静止时对称 +-1 霍尔抖动经滑窗均值后满足 LOCK-1。"""
    import time
    from Gateway.app.ota_state import StateCollector

    collector = StateCollector(require_charging_status=False)
    now = time.time()
    # Old offset outside 1.0 s window should be evicted. 超过 1.0 s 窗口的历史样本应被淘汰。
    collector.on_diagnostics(_diag_msg(now - 1.5, 40, 120))
    samples = [
        (0, 0), (0, 0), (21, 74), (-21, -74), (0, 0),
        (0, 0), (21, 74), (-21, -74), (0, 0), (21, 74),
    ]
    for idx, (vx_mm_s, vz_mrad_s) in enumerate(samples):
        collector.on_diagnostics(_diag_msg(now - 0.9 + idx * 0.1, vx_mm_s, vz_mrad_s))
    _seed_other_sources(collector, now)
    snap = collector.snapshot()
    assert snap is not None
    assert abs(snap['vx_mps']) < 0.01
    assert abs(snap['vz_rad_s']) < 0.02
    assert snap['sos_active'] is False


def test_diagnostics_preserves_sustained_slow_motion():
    """Sustained 21 mm/s motion over 0.5 s stays >= 0.021 m/s to block OTA. 连续 0.5 s 保持 21 mm/s 慢速移动不被抹零，仍阻断 OTA。"""
    import time
    from Gateway.app.ota_state import StateCollector

    collector = StateCollector(require_charging_status=False)
    now = time.time()
    # Verify invalidate('motion') clears prior zero history. 验证 invalidate('motion') 会清除先前静止历史。
    collector.on_diagnostics(_diag_msg(now - 0.8, 0, 0))
    collector.invalidate('motion')
    for idx in range(6):
        collector.on_diagnostics(_diag_msg(now - 0.5 + idx * 0.1, 21, 0))
    _seed_other_sources(collector, now)
    snap = collector.snapshot()
    assert snap is not None
    assert snap['vx_mps'] >= 0.021


def test_diagnostics_bypasses_smoothing_for_sudden_high_motion():
    """Sudden high linear/angular speed bypasses smoothing immediately. 突发较高线速度或角速度立即直通，不做平滑延迟。"""
    import time
    import pytest
    from Gateway.app.ota_state import StateCollector

    now = time.time()
    c_linear = StateCollector(require_charging_status=False)
    for idx in range(9):
        c_linear.on_diagnostics(_diag_msg(now - 0.9 + idx * 0.1, 0, 0))
    c_linear.on_diagnostics(_diag_msg(now, 100, 0))
    _seed_other_sources(c_linear, now)
    snap_lin = c_linear.snapshot()
    assert snap_lin is not None
    assert snap_lin['vx_mps'] == pytest.approx(0.1)

    c_ang = StateCollector(require_charging_status=False)
    for idx in range(9):
        c_ang.on_diagnostics(_diag_msg(now - 0.9 + idx * 0.1, 0, 0))
    c_ang.on_diagnostics(_diag_msg(now, 0, 200))
    _seed_other_sources(c_ang, now)
    snap_ang = c_ang.snapshot()
    assert snap_ang is not None
    assert snap_ang['vz_rad_s'] == pytest.approx(0.2)
