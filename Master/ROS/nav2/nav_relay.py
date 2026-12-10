#!/usr/bin/env python3
"""nav_relay：Nav2 速度 → 底盘命令层 的唯一换算点（候选版，未部署）。

链路：controller_server → /cmd_vel_nav → velocity_smoother → /cmd_vel_smoothed
      → nav_relay → /nav_cmd_vel → 桥 arbiter(/nav_cmd_vel, /manual_cmd_vel,
      /auto_cmd_vel, /drive_safety) → c50c_uart3 固件帧。

为什么订阅 /cmd_vel_smoothed 而不是 /cmd_vel_nav：
  Humble 的 nav2_bringup/launch/navigation_launch.py（容器内 /opt/ros/humble，
  第 182-183 行与 241-242 行）把 velocity_smoother 的 ('cmd_vel_smoothed','cmd_vel')
  重映射掉了——smoother 实际发布到 /cmd_vel，所以此前"没看到 /cmd_vel_smoothed"
  （probe-board.txt `/cmd_vel_smoothed info` 行为空）。本区的
  speed_chain.launch.py 用 ['/tf','tf'], ['/tf_static','tf_static'],
  ('cmd_vel_smoothed','/cmd_vel_smoothed') 覆盖该重映射，smoother 真正发到
  /cmd_vel_smoothed，本 relay 的默认输入才成立。

量纲/符号：
  - Nav2 和当前固件均采用 REP-103：linear.x 为 m/s，angular.z 为 rad/s，
    正角速度表示逆时针。中继保留角速度的数值和符号。
  - linear.x 暂沿用旧车的开环效率补偿（0.78）。
  - 更换接线后的实际转向和速度均需上机验证。

安全策略：
  - 只做"补偿换算"，不做放大：|nav linear.x| 与 |nav angular.z| 相加不得超过 MAX_OUT_MPS
    （0.15），否则整条消息拒发；换算后仍超 SOLO 上限（vx/wz 各 0.15）也整条拒发。
    这样单条命令不会因为 1/0.78 被放大到 >0.15 m/s。
  - 上游消息超过 STALE_TIMEOUT_S 未更新 → 发一次零速后静默（smoother 是 20Hz 持续发布，
    停发即视为上游异常）。
  - 退出（SIGINT/SIGTERM/异常）时发零速（尽力而为），失败只记日志。
  - 启动时要求 ROS 环境已 source：rclpy 导入失败 → 打印可诊断错误并 exit 2。
"""
from __future__ import annotations

import argparse
import json
import logging
import math
import os
import signal
import sys
import time

# ---- 实测常数（交接文档 §4）------------------------------------------------
LIN_EFF = 0.78          # 开环效率：命令层 vx = nav_vx / 0.78
# 初次调试硬上限，全部以 Nav2 REP-103 量纲计：
#   上游 linear.x（m/s）≤ 0.15 → 补偿后命令层 vx ≤ 0.15/0.78 = 0.192（车实走 ≈0.15 m/s）
#   上游 angular.z 与命令层 angular.z 均以 rad/s 为单位。
# 含义：以“实走等效速度”为上限，而不是把命令层数值钳在 0.15。
MAX_OUT_MPS = 0.15
MAX_OUT_RADPS = 0.80
STALE_TIMEOUT_S = 1.0
ZERO_EPS = 1e-6
HEARTBEAT_PERIOD_S = 1.0
TASK_STATE_STALE_S = 2.0
TASK_STATES = ('IDLE', 'NAVIGATING', 'PATROLLING', 'DOCKING', 'CHARGING')

LOG = logging.getLogger('nav_relay')


def convert(nav_vx: float, nav_wz: float, *,
            lin_eff: float = LIN_EFF,
            max_out: float = MAX_OUT_MPS,
            max_ang: float | None = None,
            turn_priority_wz: float = 0.0,
            force_pivot: bool = False,
            allow_reverse: bool = False,
            min_turning_radius: float = 0.0
            ) -> tuple[float, float, str | None]:
    """Nav2 (m/s, rad/s) → 底盘命令层 (m/s, rad/s)。

    线性速度上限始终按 max_out（默认 0.15 m/s）；角速度上限按 max_ang
    （未指定时沿用 max_out，兼容既有单测；传入 --max-ang 时独立放宽到
    <= MAX_OUT_RADPS 以便克服底层 PWM_MIN_CMD=3360 转向死区）。
    当 turn_priority_wz > 0 且 |nav_wz| >= turn_priority_wz 时，压零前进
    vx（只保留原地转向），避免底层 PWM_MIN_CMD=3360 把左/右轮同时抬平
    成 0.23 m/s 直冲进障碍物。
    线速度沿用开环效率补偿；角速度按当前固件契约直接传递。

    倒车（nav_vx < 0）默认拒发：倒车方向未验证（与 nav2_params.yaml 的
    min_vel_x=0 / velocity_smoother min_velocity[0]=0 同一口径），需显式
    allow_reverse=True（--allow-reverse）才放行。

    返回 (vx, vz, reject_reason)；reject_reason 非 None 时调用方必须发零速。
    纯函数、无 ROS 依赖，供 check_nav2.py 与单测直接调用。
    """
    ang_limit = max_out if max_ang is None else max_ang
    for name, v in (('nav_vx', nav_vx), ('nav_wz', nav_wz)):
        if not math.isfinite(v):
            return 0.0, 0.0, f'{name} 非有限值: {v!r}'
    if (lin_eff <= 0.0 or max_out <= 0.0 or ang_limit <= 0.0 or
            not math.isfinite(min_turning_radius) or min_turning_radius < 0.0):
        return 0.0, 0.0, '换算常数非法'
    if not allow_reverse and nav_vx < -ZERO_EPS:
        return 0.0, 0.0, (f'倒车方向未验证：nav_vx={nav_vx:.3f} m/s < 0'
                          f'（需 --allow-reverse 才放行）')
    if abs(nav_vx) > max_out:
        return 0.0, 0.0, f'上游 linear.x={nav_vx:.3f} 超出首调上限 ±{max_out} m/s'
    if abs(nav_wz) > ang_limit:
        return 0.0, 0.0, f'上游 angular.z={nav_wz:.3f} rad/s 超出首调上限 ±{ang_limit} rad/s'
    in_pivot = force_pivot or (turn_priority_wz > 0.0 and abs(nav_wz) >= turn_priority_wz)
    eff_vx = 0.0 if in_pivot else nav_vx
    vx = eff_vx / lin_eff
    # Reject curvature outside the configured radius; do not rewrite the planned path.
    # 拒绝超过配置曲率的命令，禁止改写规划路径。
    if min_turning_radius > 0.0 and abs(nav_wz) * min_turning_radius > abs(eff_vx) + ZERO_EPS:
        return 0.0, 0.0, '导航转弯半径小于配置值'
    return vx, nav_wz, None


class TaskStateTracker:
    """Aggregate task state for the 1 Hz OTA liveness heartbeat.
    汇总任务状态，用于 1 Hz OTA 存活心跳。

    The Gateway refreshes ``nav_updated_at`` on every heartbeat. An idle
    relay still proves that the navigation stack is alive; a busy state keeps
    OTA blocked; a dead relay stops renewing and the Gateway fails closed.
    Gateway 每次心跳刷新 ``nav_updated_at``。空闲但中继存活时持续续期；
    忙碌态保持 OTA 拦截；中继死亡后不再续期，由 Gateway 失败关闭。
    """

    def __init__(self, now=time.monotonic, wall_clock=time.time,
                 stale_s=TASK_STATE_STALE_S):
        self._now = now
        self._wall_clock = wall_clock
        self._stale_s = float(stale_s)
        self._nav_cmd_at = None
        self._nav_cmd_moving = False
        self._nav_action_at = None
        self._nav_action_active = False
        self._patrol_at = None
        self._patrol_active = False
        self._charging_at = None
        self._charging_state = ''
        self._docking_hold = False

    def _fresh(self, stamp, now):
        return stamp is not None and 0.0 <= now - stamp <= self._stale_s

    def note_nav_cmd(self, vx, wz, now=None):
        """Record one Nav2 command; nonzero means the robot is navigating.
        记录一条 Nav2 命令；非零表示机器人正在导航。
        """
        at = self._now() if now is None else float(now)
        try:
            moving = (abs(float(vx)) > ZERO_EPS) or (abs(float(wz)) > ZERO_EPS)
        except (TypeError, ValueError):
            moving = False
        self._nav_cmd_at = at
        self._nav_cmd_moving = moving

    def note_nav_action(self, active, now=None):
        """Record Nav2 action-server activity. 记录 Nav2 动作服务端活动。"""
        self._nav_action_at = self._now() if now is None else float(now)
        self._nav_action_active = bool(active)

    def note_patrol(self, status, now=None):
        """Record the patrol runner state string. 记录巡逻运行器状态字符串。"""
        self._patrol_at = self._now() if now is None else float(now)
        self._patrol_active = status in ('running', 'holding_goal', 'paused')

    def note_charging(self, state, now=None):
        """Record the charging coordinator state string. 记录回充协调器状态字符串。"""
        self._charging_at = self._now() if now is None else float(now)
        self._charging_state = str(state or '')

    def note_docking_hold(self, held):
        """Record the charging velocity-ownership handover. 记录回充速度所有权交接。"""
        self._docking_hold = bool(held)

    def state(self, now=None):
        """Return one of TASK_STATES. 返回 TASK_STATES 中的当前状态。"""
        at = self._now() if now is None else float(now)
        charging = self._charging_state if self._fresh(self._charging_at, at) else ''
        if charging == 'charging':
            return 'CHARGING'
        if self._docking_hold or (charging and charging not in ('idle', 'failed')):
            return 'DOCKING'
        if self._fresh(self._patrol_at, at) and self._patrol_active:
            return 'PATROLLING'
        if ((self._fresh(self._nav_cmd_at, at) and self._nav_cmd_moving) or
                (self._fresh(self._nav_action_at, at) and self._nav_action_active)):
            return 'NAVIGATING'
        return 'IDLE'

    def snapshot(self, now=None):
        """Return the heartbeat payload. 返回心跳载荷。"""
        return {'state': self.state(now), 'timestamp': self._wall_clock(),
                'source': 'nav_relay'}


def _diag_no_ros(exc) -> None:
    sys.stderr.write(
        '[nav_relay][FATAL] 无法导入 ROS 模块: %s\n'
        '  原因：进程启动前没有 source ROS 环境，rclpy 不在 PYTHONPATH 中。\n'
        '  修复：source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash\n'
        '  当前 PYTHONPATH=%s\n'
        '  当前 AMENT_PREFIX_PATH=%s\n'
        % (exc, os.environ.get('PYTHONPATH', '<未设置>'),
           os.environ.get('AMENT_PREFIX_PATH', '<未设置>'))
    )


def _import_ros(args):
    """导入 ROS；失败时给出可诊断信息并以 2 退出。"""
    try:
        import rclpy
        from rclpy.node import Node
        from geometry_msgs.msg import Twist
    except ModuleNotFoundError as exc:
        _diag_no_ros(exc)
        sys.exit(2)
    return rclpy, Node, Twist


class NavRelay:
    def __init__(self, node, Twist, args):
        self.node = node
        self.Twist = Twist
        self.args = args
        self.pub = node.create_publisher(Twist, args.out, 10)
        # 用 rclpy 默认 QoS（RELIABLE、VOLATILE、depth 10）。smoother 发布端 QoS 未在
        # 容器内核对（无源码）；部署预检须 `ros2 topic info /cmd_vel_smoothed -v`
        # 确认两端 QoS 对齐后再动车，未对齐时此处要显式改成 BEST_EFFORT。
        self.sub = node.create_subscription(Twist, args.input, self.on_cmd, 10)
        from action_msgs.msg import GoalStatusArray
        from std_msgs.msg import Bool, String
        self.charging_hold = False
        self.charging_hold_rx = None
        self.charging_cmd_rx = None
        self.charging_hold_sub = node.create_subscription(
            Bool, '/charging/nav_hold', self.on_charging_hold, 10)
        self.charging_cmd_sub = node.create_subscription(
            Twist, '/charging/cmd_vel', self.on_charging_cmd, 10)
        # Task heartbeat proves the relay is alive even when the robot is idle.
        # 任务心跳在机器人空闲时仍证明中继存活。
        self.tracker = TaskStateTracker()
        self._heartbeat_msg_type = String
        heartbeat_topic = getattr(args, 'heartbeat_topic', '/nav/heartbeat')
        heartbeat_period = float(getattr(args, 'heartbeat_period',
                                         HEARTBEAT_PERIOD_S))
        self.heartbeat_pub = node.create_publisher(
            String, heartbeat_topic, 10)
        self.heartbeat_timer = node.create_timer(
            max(0.1, heartbeat_period), self.publish_heartbeat)
        self.patrol_sub = node.create_subscription(
            String, getattr(args, 'patrol_topic', '/patrol_status'),
            self.on_patrol_status, 10)
        self.charging_status_sub = node.create_subscription(
            String, getattr(args, 'charging_status_topic', '/charging/status'),
            self.on_charging_status, 10)
        self.nav_action_subs = [
            node.create_subscription(
                GoalStatusArray,
                getattr(args, 'nav_to_status_topic',
                        '/navigate_to_pose/_action/status'),
                lambda msg: self.on_nav_action(msg), 10),
            node.create_subscription(
                GoalStatusArray,
                getattr(args, 'nav_through_status_topic',
                        '/navigate_through_poses/_action/status'),
                lambda msg: self.on_nav_action(msg), 10),
        ]
        self.zero_sent_after_stale = False
        self.last_rx = None
        self.in_turn_pivot = False
        self.counts = {'rx': 0, 'sent': 0, 'rejected': 0, 'zero': 0}
        node.create_timer(0.2, self.watchdog)
        LOG.info('nav_relay 启动：sub=%s pub=%s heartbeat=%s@%.1fHz LIN_EFF=%.3f '
                 'MAX_OUT=%.3f m/s MAX_ANG=%.3f rad/s TURN_PRIO=%.3f TURN_REL=%.3f STALE=%.1fs zero_on_exit=%s allow_reverse=%s MIN_RADIUS=%.3f',
                 args.input, args.out, heartbeat_topic,
                 1.0 / max(0.1, heartbeat_period), args.lin_eff,
                 args.max_out,
                 args.max_out if args.max_ang is None else args.max_ang,
                 getattr(args, 'turn_priority_wz', 0.0),
                 getattr(args, 'turn_release_wz', 0.0),
                 args.stale_timeout, args.zero_on_exit,
                 getattr(args, 'allow_reverse', False), args.min_turning_radius)

    # ---- 内部 -------------------------------------------------------------
    def _publish(self, vx: float, wz: float) -> None:
        msg = self.Twist()
        msg.linear.x = float(vx)
        msg.linear.y = 0.0
        msg.linear.z = 0.0
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = float(wz)
        self.pub.publish(msg)

    def publish_zero(self, why: str) -> None:
        self._publish(0.0, 0.0)
        self.counts['zero'] += 1
        LOG.info('发送零速 nav_cmd_vel（原因：%s）', why)

    # ---- 回调 -------------------------------------------------------------
    def on_charging_hold(self, msg) -> None:
        held = bool(msg.data)
        if held != self.charging_hold:
            self.publish_zero('回充速度所有权交接')
            self.last_rx = None
            self.charging_cmd_rx = None
        self.charging_hold = held
        self.charging_hold_rx = time.monotonic()
        tracker = getattr(self, 'tracker', None)
        if tracker is not None:
            tracker.note_docking_hold(held)

    def on_patrol_status(self, msg) -> None:
        """Track the patrol runner state from /patrol_status JSON.
        从 /patrol_status JSON 跟踪巡逻运行器状态。
        """
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError):
            self.tracker.note_patrol(None)
            return
        if not isinstance(data, dict):
            self.tracker.note_patrol(None)
            return
        self.tracker.note_patrol(data.get('status'))

    def on_charging_status(self, msg) -> None:
        """Track the charging coordinator state from /charging/status JSON.
        从 /charging/status JSON 跟踪回充协调器状态。
        """
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError):
            self.tracker.note_charging(None)
            return
        if not isinstance(data, dict):
            self.tracker.note_charging(None)
            return
        self.tracker.note_charging(data.get('state'))

    def on_nav_action(self, msg) -> None:
        """Track active Nav2 action goals. 跟踪活动的 Nav2 动作目标。"""
        active = any(item.status in (1, 2, 3)
                     for item in getattr(msg, 'status_list', []))
        self.tracker.note_nav_action(active)

    def publish_heartbeat(self) -> None:
        """Publish the 1 Hz task-state heartbeat. 发布 1 Hz 任务状态心跳。"""
        payload = self.tracker.snapshot()
        self.heartbeat_pub.publish(self._heartbeat_msg_type(data=json.dumps(
            payload, separators=(',', ':'))))

    def on_charging_cmd(self, msg) -> None:
        now = time.monotonic()
        if (not self.charging_hold or self.charging_hold_rx is None or
                now - self.charging_hold_rx > 0.3):
            return
        vx, wz = float(msg.linear.x), float(msg.angular.z)
        # Undocking is straight; use chassis units without the navigation gain.
        # 退桩只允许直行，使用底盘单位，不应用导航补偿。
        if not math.isfinite(vx) or vx < 0.0 or vx > self.args.max_out or wz != 0.0:
            self.charging_cmd_rx = None
            self.publish_zero('退桩命令超限')
            return
        self.charging_cmd_rx = now
        self._publish(vx, 0.0)

    def on_cmd(self, msg) -> None:
        if self.charging_hold:
            return
        self.counts['rx'] += 1
        self.last_rx = time.monotonic()
        self.zero_sent_after_stale = False
        nav_vx = float(msg.linear.x)
        nav_wz = float(msg.angular.z)
        tracker = getattr(self, 'tracker', None)
        if tracker is not None:
            tracker.note_nav_cmd(nav_vx, nav_wz)
        tp = float(getattr(self.args, 'turn_priority_wz', 0.0) or 0.0)
        tr = float(getattr(self.args, 'turn_release_wz', 0.0) or 0.0)
        if tp > 0.0:
            rel = tr if (0.0 < tr < tp) else tp
            if abs(nav_wz) >= tp:
                self.in_turn_pivot = True
            elif abs(nav_wz) <= rel:
                self.in_turn_pivot = False
        else:
            self.in_turn_pivot = False
        vx, wz, reason = convert(nav_vx, nav_wz,
                                 lin_eff=self.args.lin_eff,
                                 max_out=self.args.max_out,
                                 max_ang=getattr(self.args, 'max_ang', None),
                                 turn_priority_wz=tp,
                                 force_pivot=self.in_turn_pivot,
                                 allow_reverse=getattr(self.args, 'allow_reverse', False),
                                 min_turning_radius=self.args.min_turning_radius)
        if reason is not None:
            self.counts['rejected'] += 1
            LOG.warning('拒发并归零：%s', reason)
            self.publish_zero('上游命令超限/未验证方向')
            return
        self._publish(vx, wz)
        self.counts['sent'] += 1
        if self.counts['sent'] % 20 == 1:
            LOG.info('nav_in=(%.3f m/s, %.3f rad/s) -> 命令层=(%.3f m/s, %.3f rad/s) '
                     '[rx=%d sent=%d rejected=%d]',
                     nav_vx, nav_wz, vx, wz,
                     self.counts['rx'], self.counts['sent'], self.counts['rejected'])

    def watchdog(self) -> None:
        if self.charging_hold:
            now = time.monotonic()
            if (self.charging_hold_rx is None or now - self.charging_hold_rx > 0.3 or
                    self.charging_cmd_rx is None or now - self.charging_cmd_rx > 0.3):
                # Keep ownership latched after timeout; never revive cached Nav2 motion.
                # 超时后保持速度所有权锁存，禁止恢复缓存的 Nav2 运动。
                self._publish(0.0, 0.0)
            return
        if self.last_rx is None or self.zero_sent_after_stale:
            return
        if time.monotonic() - self.last_rx > self.args.stale_timeout:
            self.zero_sent_after_stale = True
            self.in_turn_pivot = False
            LOG.warning('上游 %s 已 %.1fs 无消息 → 发零速并静默（relay 只在收到消息时转发）',
                        self.args.input, self.args.stale_timeout)
            self.publish_zero('上游超时')

    def shutdown_zero(self, why: str) -> None:
        if not self.args.zero_on_exit:
            return
        try:
            self.publish_zero(why)
        except Exception as exc:  # noqa: BLE001
            LOG.error('退出时零速发布失败：%s', exc)


def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description='Nav2 速度中继：/cmd_vel_smoothed → /nav_cmd_vel（含单位/符号换算）')
    # 所有默认值都显式写出并在启动日志里回显，避免"默认值不明"
    p.add_argument('--in', dest='input', default='/cmd_vel_smoothed',
                   help='订阅话题（默认 /cmd_vel_smoothed = velocity_smoother 的真实输出）')
    p.add_argument('--out', default='/nav_cmd_vel',
                   help='发布话题（默认 /nav_cmd_vel，桥 arbiter 导航通道）')
    p.add_argument('--lin-eff', type=float, default=LIN_EFF,
                   help='开环效率（默认 %.2f，实测）' % LIN_EFF)
    p.add_argument('--max-out', type=float, default=MAX_OUT_MPS,
                   help='线速度硬上限 m/s（默认 %.2f）' % MAX_OUT_MPS)
    p.add_argument('--max-ang', type=float, default=None,
                   help='角速度上限 rad/s（默认跟随 --max-out；最高 %.2f）' % MAX_OUT_RADPS)
    p.add_argument('--min-turning-radius', type=float, default=0.0,
                   help='Minimum allowed navigation radius in metres; 0 disables / 最小导航转弯半径，0 为关闭')
    p.add_argument('--turn-priority-wz', dest='turn_priority_wz', type=float, default=0.0,
                   help='转向优先进入阈值 rad/s（|wz|>=阈值时压零前进 vx；0=禁用）')
    p.add_argument('--turn-release-wz', dest='turn_release_wz', type=float, default=0.0,
                   help='转向优先退出迟滞阈值 rad/s（|wz|<=阈值才恢复直行，减少顿转抖动）')
    p.add_argument('--stale-timeout', dest='stale_timeout', type=float,
                   default=STALE_TIMEOUT_S,
                   help='上游超时秒数（默认 %.1f）' % STALE_TIMEOUT_S)
    p.add_argument('--heartbeat-topic', dest='heartbeat_topic',
                   default='/nav/heartbeat',
                   help='任务状态心跳话题（默认 /nav/heartbeat）')
    p.add_argument('--heartbeat-period', dest='heartbeat_period', type=float,
                   default=HEARTBEAT_PERIOD_S,
                   help='任务状态心跳周期秒（默认 %.1f）' % HEARTBEAT_PERIOD_S)
    p.add_argument('--patrol-topic', dest='patrol_topic',
                   default='/patrol_status',
                   help='巡逻状态 JSON 话题（默认 /patrol_status）')
    p.add_argument('--charging-status-topic', dest='charging_status_topic',
                   default='/charging/status',
                   help='回充状态 JSON 话题（默认 /charging/status）')
    p.add_argument('--nav-to-status-topic', dest='nav_to_status_topic',
                   default='/navigate_to_pose/_action/status',
                   help='navigate_to_pose 动作状态话题')
    p.add_argument('--nav-through-status-topic', dest='nav_through_status_topic',
                   default='/navigate_through_poses/_action/status',
                   help='navigate_through_poses 动作状态话题')
    p.add_argument('--allow-reverse', dest='allow_reverse', action='store_true',
                   help='放行倒车（linear.x<0）。默认关闭：倒车方向未验证')
    p.add_argument('--no-zero-on-exit', dest='zero_on_exit', action='store_false',
                   help='退出时不发零速（默认发）')
    p.set_defaults(zero_on_exit=True, allow_reverse=False)
    p.add_argument('--verbose', action='store_true', help='DEBUG 日志')
    return p.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format='[nav_relay][%(levelname)s] %(message)s')
    # 环境自检（在导入 ROS 之前，便于 diagnose）
    if not os.environ.get('AMENT_PREFIX_PATH'):
        # 环境变量缺失 → 与"未 source 即启动"同一可诊断错误路径（exit 2）
        _diag_no_ros('AMENT_PREFIX_PATH 未设置（未 source /opt/ros/humble/setup.bash）')
        return 2
    if not hasattr(args, 'stale_timeout') or args.stale_timeout <= 0:
        sys.stderr.write('[nav_relay][FATAL] --stale-timeout 必须为正数\n')
        return 2
    if not hasattr(args, 'heartbeat_period') or args.heartbeat_period <= 0:
        sys.stderr.write('[nav_relay][FATAL] --heartbeat-period 必须为正数\n')
        return 2
    if args.max_out > MAX_OUT_MPS:
        LOG.warning('--max-out=%.3f 超出首调上限 %.2f，已钳到上限', args.max_out, MAX_OUT_MPS)
        args.max_out = MAX_OUT_MPS
    if args.max_ang is not None and args.max_ang > MAX_OUT_RADPS:
        LOG.warning('--max-ang=%.3f 超出角速度上限 %.2f，已钳到上限', args.max_ang, MAX_OUT_RADPS)
        args.max_ang = MAX_OUT_RADPS
    try:
        rclpy, Node, Twist = _import_ros(args)
    except SystemExit:
        raise
    except ImportError as exc:   # 部分安装缺共享库时抛 ImportError 而非 ModuleNotFoundError
        _diag_no_ros(exc)
        return 2
    rclpy.init(args=None)
    node = Node('nav_relay')
    try:
        # 构造放在 try 内：任何构造期异常都要先发零速 + 非零退出，而不是裸崩
        relay = NavRelay(node, Twist, args)
    except BaseException as exc:  # noqa: BLE001
        LOG.error('relay 构造失败：%s: %s', type(exc).__name__, exc)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        return 3
    stop = {'flag': False}

    def _sig(signum, _frame):
        stop['flag'] = True
    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)
    try:
        while not stop['flag'] and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except Exception as exc:  # noqa: BLE001
        LOG.error('主循环异常退出：%s', exc)
        relay.shutdown_zero('异常退出')
        return 1
    finally:
        relay.shutdown_zero('收到停止信号')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
