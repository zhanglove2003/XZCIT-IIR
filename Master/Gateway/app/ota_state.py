"""Collect real ROS telemetry for OTA safety checks (read-only OTA boundary).
收集真实 ROS 遥测数据，用于 OTA 安全检查（OTA 只读边界）。

Boundary: this collector is read-only in the OTA flow — it only keeps in-memory
snapshots of subscribed ROS telemetry and never writes OTA state, never switches
``/opt/iir/current``, and never persists OTA job state. The OTA agent
(``Master/OTA``) is the sole OTA state writer.
边界：本采集器在 OTA 流程中只读——仅保存订阅到的 ROS 遥测的内存快照，绝不写入
OTA 状态、绝不切换 ``/opt/iir/current``、绝不持久化 OTA 作业状态。OTA 状态唯一
写入者为 ``Master/OTA``。
"""

from collections import deque
import json
import math
import threading
import time


def stamp_seconds(stamp):
    """Convert a ROS timestamp to seconds. 将 ROS 时间戳转换为秒。"""
    return stamp.sec + stamp.nanosec / 1e9


class StateCollector:
    """Collect independently timestamped state. 收集独立时间戳的状态。"""
    def __init__(self, *, require_charging_status: bool = True):
        self._sources = {}
        self._motion_samples = deque()
        self._lock = threading.Lock()
        self._require_charging_status = bool(require_charging_status)
        self._seen_charging_coordinator = False

    def close(self):
        """Release collector resources. 释放采集器资源。"""
        pass

    def update(self, source, values, timestamp):
        """Store one source sample. 保存一个来源样本。"""
        with self._lock:
            self._sources[source] = (timestamp, values)

    def snapshot(self):
        """Return complete fresh telemetry or None. 返回完整新鲜遥测，否则返回 None。"""
        with self._lock:
            sources = dict(self._sources)
            seen_coord = self._seen_charging_coordinator
        need_charging = self._require_charging_status or seen_coord
        required = {'motion', 'battery', 'dock', 'patrol', 'version', 'nav_heartbeat'}
        if need_charging:
            required.add('charging')
        if not required <= set(sources):
            return None
        now = time.time()
        required_samples = {name: sources[name] for name in required}
        if any(not math.isfinite(stamp) or not 0 <= now - stamp <= 2
               for stamp, _ in required_samples.values()):
            return None
        result = {'timestamp': min(stamp for stamp, _ in required_samples.values()),
                  'fw_version_timestamp': sources['version'][0]}
        for _, values in required_samples.values():
            result.update(values)
        allow_recharge = result.pop('allow_recharge', None)
        if not need_charging:
            # Firmware allow_recharge evidence is mandatory when coordinator is disabled.
            # 禁用回充协调器时，必须提供固件 allow_recharge 状态证据。
            if allow_recharge is None:
                return None
            result['dock_active'] = bool(allow_recharge)
        else:
            result['dock_active'] = bool(result['dock_active']) or bool(allow_recharge)
        nav_active = bool(result.pop('nav_heartbeat_active'))
        result.pop('nav_to_active', None)
        result.pop('nav_through_active', None)
        # Action status is optional evidence: only a fresh active goal blocks.
        # 动作状态是可选证据：只有新鲜且活动中的目标才参与拦截。
        for source in ('nav_to', 'nav_through'):
            stamp, values = sources.get(source, (None, {}))
            if (stamp is not None and math.isfinite(stamp)
                    and 0 <= now - stamp <= 2):
                nav_active = nav_active or bool(values.get(source + '_active'))
        result['nav_active'] = result['nav_active'] or nav_active
        result['nav_updated_at'] = sources['nav_heartbeat'][0]
        return result

    def on_diagnostics(self, msg):
        """Collect chassis diagnostics. 采集底盘诊断数据。"""
        for status in msg.status:
            if status.name != 'chassis' or status.hardware_id != 'c50c_uart3':
                continue
            values = {item.key: item.value for item in status.values}
            try:
                vx = float(values['vx_mm_s']) / 1000
                vz = float(values['yaw_rate_mrad_s']) / 1000
                stop_flag = int(values['stop_flag'])
                if not math.isfinite(vx) or not math.isfinite(vz):
                    raise ValueError('non-finite velocity')
                stamp = stamp_seconds(msg.header.stamp)
                with self._lock:
                    # Reset history on ROS clock regression; smooth 1.0 s window to cancel
                    # symmetric +-1 Hall-edge chatter while keeping fail-closed high-speed bypass.
                    # 时钟回退时清空历史；使用 1.0 s 滑窗均值抑制静止 +-1 霍尔抖动，同时对高速突变直通。
                    if self._motion_samples and stamp < self._motion_samples[-1][0]:
                        self._motion_samples.clear()
                    self._motion_samples.append((stamp, vx, vz))
                    while self._motion_samples and (stamp - self._motion_samples[0][0]) > 1.0:
                        self._motion_samples.popleft()
                    count = len(self._motion_samples)
                    avg_vx = sum(item[1] for item in self._motion_samples) / count
                    avg_vz = sum(item[2] for item in self._motion_samples) / count
                if abs(vx) >= 0.05 or abs(vz) >= 0.16:
                    reported_vx, reported_vz = vx, vz
                else:
                    reported_vx, reported_vz = avg_vx, avg_vz
                self.update('motion', {'vx_mps': reported_vx, 'vz_rad_s': reported_vz,
                                       'sos_active': bool(stop_flag & 2)}, stamp)
            except (KeyError, ValueError, TypeError):
                self.invalidate('motion')

    def invalidate(self, source):
        """Discard invalid source data. 丢弃无效来源数据。"""
        with self._lock:
            self._sources.pop(source, None)
            if source == 'motion':
                self._motion_samples.clear()

    def on_battery(self, msg):
        """Collect measured battery percentage. 采集电池百分比测量值。"""
        try:
            value = float(msg.percentage)
        except (TypeError, ValueError):
            self.invalidate('battery')
            return
        if not math.isfinite(value) or not 0 <= value <= 1:
            self.invalidate('battery')
            return
        self.update('battery', {'battery_pct': value * 100}, stamp_seconds(msg.header.stamp))

    def on_dock(self, msg):
        """Collect chassis charging state. 采集底盘充电状态。"""
        values = {item.key: item.value for item in msg.values}
        if msg.name != 'chassis_dock' or msg.hardware_id != 'c50c_uart3' or values.get('charging') not in ('true', 'false'):
            self.invalidate('dock')
            return
        allow_raw = values.get('allow_recharge')
        if allow_raw is not None and allow_raw not in ('true', 'false'):
            self.invalidate('dock')
            return
        try:
            self.update('dock', {
                'charging': values['charging'] == 'true',
                'allow_recharge': None if allow_raw is None else (allow_raw == 'true'),
            }, float(values['timestamp']))
        except (KeyError, ValueError, TypeError):
            self.invalidate('dock')

    def on_patrol(self, msg):
        """Collect patrol and local navigation state. 采集巡逻及本地导航状态。"""
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict) or not isinstance(data.get('nav'), dict):
                raise ValueError('invalid patrol message')
            nav = data['nav']
            if data['ota_valid'] is not True or nav['client'] is not True:
                raise ValueError('state unavailable')
            if data['status'] not in ('idle', 'running', 'holding_goal', 'paused', 'stopped', 'failed'):
                raise ValueError('unknown patrol state')
            if nav['state'] not in ('idle', 'sending', 'active', 'done', 'failed', 'canceled'):
                raise ValueError('unknown navigation state')
            self.update('patrol', {'patrol_active': data['status'] in ('running', 'holding_goal', 'paused'),
                                   'nav_active': nav['state'] in ('sending', 'active')}, float(data['ota_timestamp']))
        except (ValueError, TypeError, KeyError):
            self.invalidate('patrol')

    def on_charging(self, msg):
        """Collect charging coordinator state. 采集回充协调器状态。"""
        with self._lock:
            # Latch coordinator presence so subsequent stale/missing messages stay fail-closed.
            # 锁存协调器在场标记，确保后续消息过期或缺失时保持失败关闭。
            self._seen_charging_coordinator = True
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                raise ValueError('invalid charging message')
            state = data['state']
            if not isinstance(state, str) or not state:
                raise ValueError('unknown charging state')
            self.update('charging', {'dock_active': state != 'idle'}, float(data['timestamp']))
        except (ValueError, TypeError, KeyError):
            self.invalidate('charging')

    def on_version(self, msg):
        """Collect the reported firmware version. 采集固件上报版本。"""
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                raise ValueError('invalid version message')
            version = data['version']
            if not isinstance(version, str) or not version:
                raise ValueError('missing version')
            self.update('version', {'fw_version': version}, float(data['timestamp']))
        except (ValueError, TypeError, KeyError):
            self.invalidate('version')

    def on_nav_status(self, source, msg):
        """Collect action server goal states. 采集动作服务端目标状态。"""
        statuses = [item.status for item in msg.status_list]
        if any(status not in (1, 2, 3, 4, 5, 6) for status in statuses):
            self.invalidate(source)
            return
        self.update(source, {source + '_active': any(status in (1, 2, 3) for status in statuses)}, time.time())

    @property
    def nav_updated_at(self):
        """Return the last heartbeat timestamp, or None. 返回最近心跳时间戳，否则 None。"""
        with self._lock:
            sample = self._sources.get('nav_heartbeat')
        return None if sample is None else sample[0]

    def on_nav_heartbeat(self, msg):
        """Collect the 1 Hz Nav2 task-state heartbeat. 采集 1 Hz Nav2 任务状态心跳。"""
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                raise ValueError('invalid heartbeat message')
            state = str(data['state']).strip().upper()
            if state not in ('IDLE', 'NAVIGATING', 'PATROLLING', 'DOCKING', 'CHARGING'):
                raise ValueError('unknown task state')
            stamp = float(data['timestamp'])
            if not math.isfinite(stamp):
                raise ValueError('non-finite heartbeat timestamp')
            self.update('nav_heartbeat', {'nav_heartbeat_active': state != 'IDLE'}, stamp)
        except (ValueError, TypeError, KeyError):
            self.invalidate('nav_heartbeat')


class RosStateCollector(StateCollector):
    """Subscribe to ROS telemetry. 订阅 ROS 遥测。"""
    def __init__(self, *, require_charging_status: bool = True):
        super().__init__(require_charging_status=require_charging_status)
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
        from sensor_msgs.msg import BatteryState
        from std_msgs.msg import String
        from action_msgs.msg import GoalStatusArray

        self._context = Context()
        rclpy.init(context=self._context)
        self._node = rclpy.create_node('iir_gateway_ota_state', context=self._context)
        self._node.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics, 10)
        self._node.create_subscription(DiagnosticStatus, '/chassis/dock_status', self.on_dock, 10)
        self._node.create_subscription(BatteryState, '/battery_state', self.on_battery, qos_profile_sensor_data)
        self._node.create_subscription(String, '/patrol_status', self.on_patrol, 10)
        self._node.create_subscription(String, '/charging/status', self.on_charging, 10)
        self._node.create_subscription(String, '/chassis/version', self.on_version, 10)
        self._node.create_subscription(String, '/nav/heartbeat', self.on_nav_heartbeat, 10)
        self._node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                       lambda msg: self.on_nav_status('nav_to', msg), 10)
        self._node.create_subscription(GoalStatusArray, '/navigate_through_poses/_action/status',
                                       lambda msg: self.on_nav_status('nav_through', msg), 10)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def close(self):
        """Stop the ROS executor. 停止 ROS 执行器。"""
        self._executor.shutdown()
        self._thread.join()
        self._node.destroy_node()
        self._context.shutdown()
