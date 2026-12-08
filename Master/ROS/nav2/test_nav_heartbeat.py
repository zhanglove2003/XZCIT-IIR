"""Task-state heartbeat tests for the Nav2 relay (no ROS installation).
Nav2 中继任务状态心跳测试（无需 ROS 安装）。
"""
import importlib.util
import json
import sys
import types
from pathlib import Path
from types import SimpleNamespace

spec = importlib.util.spec_from_file_location(
    'nav_relay_heartbeat', Path(__file__).with_name('nav_relay.py'))
relay_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(relay_module)

TaskStateTracker = relay_module.TaskStateTracker


class Clock:
    def __init__(self):
        self.value = 100.0

    def __call__(self):
        return self.value

    def advance(self, seconds):
        self.value += seconds


def tracker():
    clock = Clock()
    return TaskStateTracker(now=clock, wall_clock=lambda: 1_760_000_000.0,
                            stale_s=2.0), clock


def test_idle_without_any_task_source():
    state, _ = tracker()
    assert state.state() == 'IDLE'
    assert state.snapshot()['state'] == 'IDLE'


def test_nonzero_nav_command_marks_navigating_and_zero_marks_idle():
    state, clock = tracker()
    state.note_nav_cmd(0.1, 0.0)
    assert state.state() == 'NAVIGATING'
    state.note_nav_cmd(0.0, 0.0)
    assert state.state() == 'IDLE'
    clock.advance(2.01)
    assert state.state() == 'IDLE'


def test_nav_action_activity_marks_navigating_until_stale():
    state, clock = tracker()
    state.note_nav_action(True)
    assert state.state() == 'NAVIGATING'
    clock.advance(2.01)
    assert state.state() == 'IDLE'


def test_patrol_running_and_paused_are_patrolling():
    state, clock = tracker()
    state.note_patrol('running')
    assert state.state() == 'PATROLLING'
    state.note_patrol('paused')
    assert state.state() == 'PATROLLING'
    state.note_patrol('idle')
    assert state.state() == 'IDLE'
    clock.advance(2.01)
    assert state.state() == 'IDLE'


def test_charging_states_have_priority_over_navigation():
    state, _ = tracker()
    state.note_nav_cmd(0.1, 0.0)
    state.note_charging('docking')
    assert state.state() == 'DOCKING'
    state.note_charging('charging')
    assert state.state() == 'CHARGING'
    state.note_charging('failed')
    assert state.state() == 'NAVIGATING'


def test_docking_hold_is_docking_and_stays_latched():
    state, _ = tracker()
    state.note_docking_hold(True)
    assert state.state() == 'DOCKING'
    state.note_docking_hold(False)
    assert state.state() == 'IDLE'


def test_stale_charging_status_falls_back_to_idle():
    state, clock = tracker()
    state.note_charging('charging')
    assert state.state() == 'CHARGING'
    clock.advance(2.01)
    assert state.state() == 'IDLE'


def test_snapshot_contains_state_timestamp_and_source():
    state, _ = tracker()
    payload = state.snapshot()
    assert payload == {'state': 'IDLE', 'timestamp': 1_760_000_000.0,
                       'source': 'nav_relay'}


def test_default_heartbeat_is_one_hz():
    args = relay_module.parse_args([])
    assert args.heartbeat_period == 1.0
    assert args.heartbeat_topic == '/nav/heartbeat'


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeString:
    def __init__(self, data):
        self.data = data


def test_publish_heartbeat_serializes_current_state():
    relay = relay_module.NavRelay.__new__(relay_module.NavRelay)
    relay.tracker = TaskStateTracker(now=lambda: 1.0,
                                     wall_clock=lambda: 1_760_000_000.0)
    relay._heartbeat_msg_type = FakeString
    relay.heartbeat_pub = FakePublisher()
    relay.publish_heartbeat()
    payload = json.loads(relay.heartbeat_pub.messages[-1].data)
    assert payload['state'] == 'IDLE'
    assert payload['timestamp'] == 1_760_000_000.0


def test_heartbeat_payload_matches_gateway_state_contract():
    """The JSON payload carries exactly the states the Gateway accepts.
    心跳 JSON 只携带 Gateway 接受的五种任务状态与 Unix 秒时间戳。
    """
    state, _ = tracker()
    assert state.snapshot()['state'] in relay_module.TASK_STATES
    assert relay_module.TASK_STATES == (
        'IDLE', 'NAVIGATING', 'PATROLLING', 'DOCKING', 'CHARGING')
    state.note_nav_action(True)
    assert state.snapshot()['state'] == 'NAVIGATING'
    state.note_nav_action(False)
    state.note_patrol('running')
    assert state.snapshot()['state'] == 'PATROLLING'
    state.note_patrol('idle')
    state.note_charging('docking')
    assert state.snapshot()['state'] == 'DOCKING'
    state.note_charging('charging')
    assert state.snapshot()['state'] == 'CHARGING'
    state.note_charging('idle')
    assert state.snapshot()['state'] == 'IDLE'


class FakeNode:
    """Minimal rclpy node double recording publishers and timers.
    记录发布器与定时器的最小 rclpy 节点替身。
    """

    def __init__(self):
        self.publishers = []
        self.subscriptions = []
        self.timers = []

    def create_publisher(self, msg_type, topic, qos):
        self.publishers.append((msg_type, topic, qos))
        return FakePublisher()

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subscriptions.append((msg_type, topic, callback, qos))
        return object()

    def create_timer(self, period, callback):
        self.timers.append((period, callback))
        return object()


class FakeTwist:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)


def test_relay_registers_one_hz_heartbeat_timer(monkeypatch):
    """The live relay must register a 1 Hz timer on /nav/heartbeat.
    运行中的中继必须在 /nav/heartbeat 上注册 1 Hz 定时器。
    """
    action_msgs = types.ModuleType('action_msgs')
    action_msgs_msg = types.ModuleType('action_msgs.msg')
    action_msgs_msg.GoalStatusArray = type('GoalStatusArray', (), {})
    std_msgs = types.ModuleType('std_msgs')
    std_msgs_msg = types.ModuleType('std_msgs.msg')

    class Bool:
        pass

    class String:
        def __init__(self, data=''):
            self.data = data

    std_msgs_msg.Bool = Bool
    std_msgs_msg.String = String
    monkeypatch.setitem(sys.modules, 'action_msgs', action_msgs)
    monkeypatch.setitem(sys.modules, 'action_msgs.msg', action_msgs_msg)
    monkeypatch.setitem(sys.modules, 'std_msgs', std_msgs)
    monkeypatch.setitem(sys.modules, 'std_msgs.msg', std_msgs_msg)

    node = FakeNode()
    relay = relay_module.NavRelay(
        node, FakeTwist, relay_module.parse_args([]))
    assert node.timers[0][0] == 1.0
    assert node.timers[0][1] == relay.publish_heartbeat
    assert any(topic == '/nav/heartbeat' for _, topic, _ in node.publishers)
