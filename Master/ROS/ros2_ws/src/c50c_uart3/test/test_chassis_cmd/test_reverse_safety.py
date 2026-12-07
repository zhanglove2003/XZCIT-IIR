"""前向障碍期间，倒车许可必须绑定到底盘最终选中的导航命令。"""

import json
from types import SimpleNamespace

import pytest

from c50c_uart3.chassis_cmd.arbiter import Arbiter, ZeroReason
from c50c_uart3.chassis_cmd.chain import StraightCommandChain
from c50c_uart3.chassis_cmd.ros_input import RosStraightInput


def ready(clock):
    arb = Arbiter(safety_max_age_s=0.5)
    arb.on_publisher_count(1, 0, manual_publishers=1, auto_publishers=1)
    arb.mark_receiver_clean(simulated=True)
    arb.on_firmware_confirm(True)
    arb.on_safety_permission(True, 'ok', 0.4, clock())
    assert arb.evaluate(clock()).is_zero
    return arb


def front_obstacle(arb, clock, *, rear=True, left=True, right=True, ttl=0.4):
    arb.on_safety_permission(False, 'obstacle_stop', ttl, clock(),
                             reverse={'allowed': rear, 'left': left, 'right': right})


def test_front_obstacle_accepts_new_nav_reverse_only(clock):
    arb = ready(clock)
    arb.on_nav_cmd(0.1, 0.0, 0.0, clock())
    front_obstacle(arb, clock)
    assert arb.evaluate(clock()).is_zero  # 旧前进命令已丢弃。
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert not arb.evaluate(clock()).is_zero
    arb.on_nav_cmd(0.1, 0.0, 0.0, clock())
    assert arb.evaluate(clock()).is_zero


@pytest.mark.parametrize('channel', ['manual', 'auto', 'demo'])
def test_front_obstacle_does_not_grant_other_sources(clock, channel):
    arb = ready(clock)
    front_obstacle(arb, clock)
    getattr(arb, f'on_{channel}_cmd')(-0.1, 0.0, 0.0, clock())
    assert arb.evaluate(clock()).is_zero


@pytest.mark.parametrize('wz,left,right,permitted', [
    (0.2, True, False, True),
    (0.2, False, True, False),
    (-0.2, False, True, True),
    (-0.2, True, False, False),
])
def test_reverse_turn_requires_its_side(clock, wz, left, right, permitted):
    arb = ready(clock)
    front_obstacle(arb, clock, left=left, right=right)
    arb.on_nav_cmd(-0.1, 0.0, wz, clock())
    assert arb.evaluate(clock()).is_zero is not permitted


def test_reverse_is_blocked_for_other_denials_or_blocked_rear(clock):
    arb = ready(clock)
    front_obstacle(arb, clock, rear=False)
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert arb.evaluate(clock()).is_zero
    arb.on_safety_permission(False, 'ultrasonic_stop', 0.4, clock(),
                             reverse={'allowed': True, 'left': True, 'right': True})
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert arb.evaluate(clock()).is_zero


def test_reverse_permission_expires_and_old_command_does_not_resume(clock):
    arb = ready(clock)
    front_obstacle(arb, clock, ttl=0.1)
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert not arb.evaluate(clock()).is_zero
    clock.advance(0.11)
    assert arb.evaluate(clock()).is_zero
    front_obstacle(arb, clock)
    assert arb.evaluate(clock()).is_zero
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert not arb.evaluate(clock()).is_zero


def test_manual_command_suppresses_nav_reverse(clock):
    arb = ready(clock)
    front_obstacle(arb, clock)
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert not arb.evaluate(clock()).is_zero
    arb.on_manual_cmd(0.1, 0.0, 0.0, clock())
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert arb.evaluate(clock()).is_zero


def test_guard_stop_and_multiple_publishers_still_block_reverse(clock):
    arb = ready(clock)
    front_obstacle(arb, clock)
    arb.on_guard_stop(True)
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert arb.evaluate(clock()).is_zero
    arb.on_guard_stop(False)
    arb.on_publisher_count(2, 0, manual_publishers=1, auto_publishers=1)
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert arb.evaluate(clock()).zero_reason is ZeroReason.AMBIGUOUS_SOURCES


def test_safety_message_transports_directional_grant(clock):
    arb = ready(clock)
    adapter = RosStraightInput(StraightCommandChain(arb), enabled=True, clock=clock)
    payload = {'v': 1, 'allowed': False, 'reason': 'obstacle_stop', 'ttl_s': 0.4,
               'reverse': {'allowed': True, 'left': True, 'right': True}}
    assert adapter.on_safety(SimpleNamespace(data=json.dumps(payload)))
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert not arb.evaluate(clock()).is_zero
    payload['reverse']['allowed'] = 'true'
    assert not adapter.on_safety(SimpleNamespace(data=json.dumps(payload)))
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert arb.evaluate(clock()).is_zero


def test_reverse_permission_recovery_never_revives_older_command(clock):
    arb = ready(clock)
    front_obstacle(arb, clock)
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert not arb.evaluate(clock()).is_zero
    front_obstacle(arb, clock, rear=False)
    assert arb.evaluate(clock()).is_zero
    front_obstacle(arb, clock)
    assert arb.evaluate(clock()).is_zero


def test_manual_stop_blocks_new_reverse_during_hold(clock):
    arb = ready(clock)
    front_obstacle(arb, clock)
    arb.on_manual_cmd(0.0, 0.0, 0.0, clock())
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert arb.evaluate(clock()).is_zero
    clock.advance(0.36)
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert not arb.evaluate(clock()).is_zero


def test_reverse_message_arrival_after_lease_expiry_does_not_revive_command(clock):
    arb = ready(clock)
    front_obstacle(arb, clock, ttl=0.1)
    arb.on_nav_cmd(-0.1, 0.0, 0.0, clock())
    assert not arb.evaluate(clock()).is_zero
    clock.advance(0.11)
    front_obstacle(arb, clock)
    assert arb.evaluate(clock()).is_zero


def test_only_finite_twists_with_zero_lateral_velocity_can_reverse(clock):
    arb = ready(clock)
    front_obstacle(arb, clock)
    for vx, vy, wz in ((-0.1, 0.1, 0.0), (0.0, 0.0, 0.1),
                       (float('nan'), 0.0, 0.0), (-0.1, 0.0, float('nan'))):
        arb.on_nav_cmd(vx, vy, wz, clock())
        assert arb.evaluate(clock()).is_zero
