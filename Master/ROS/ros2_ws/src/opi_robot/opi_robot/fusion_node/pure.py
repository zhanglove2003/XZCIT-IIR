"""Pure fusion helpers (no rclpy, no ROS message types).

Extracted from ``fusion_node.py`` so the ROS node keeps lifecycle/publisher/
timer wiring while angle math, frame-age parsing, motion direction selection,
heading PI correction and diagnostic state extraction stay pure and testable.

从 ``fusion_node.py`` 提取的纯函数：角度归一、帧龄解析、运动方向选择、航向 PI
修正与诊断 state 解析，均不依赖 rclpy，节点只负责接线。
"""
import math

HEALTHY_STATE = 'healthy'
#: 方向门帧龄上限（秒）：与 ``ScanFreshness``/``motion_check.STALE_S`` 同口径。
DEFAULT_SCAN_STALE_S = 0.5
#: header 帧龄超过它即判"时间戳不可用"（时钟域不符），不是"未填"。
MAX_PLAUSIBLE_FRAME_AGE_S = 60.0
# 动作层使用现场纸箱验证的 LaserScan 左 +90°、右 −90°。
LEFT_DEG = 90.0
RIGHT_DEG = -90.0


def wrap_angle(a):
    """角度归一到 (-π, π]。"""
    return math.atan2(math.sin(a), math.cos(a))


def frame_age_from_stamp(stamp, now):
    """原始 ``header.stamp`` 帧龄（秒）；未填/不可用返回 None。

    - ``stamp`` 缺失、字段缺失、非有限 → None（由调用方按陈旧处理）；
    - 全零时间戳 = rclpy ``Time()`` 的默认值（本车 lidar 固件未给时间时
      就是它），**不代表 1970 年** → None；
    - 帧龄远大于任何合法链路延迟（时间戳来自另一个时钟域）→ None；
      这不是"陈旧证据"，而是"时间戳不可用"，不能拿它冒充新鲜。
    """
    if stamp is None:
        return None
    try:
        sec = getattr(stamp, 'sec', None)
        nsec = getattr(stamp, 'nanosec', None)
        if sec is None or nsec is None:
            return None
        t = float(sec) + float(nsec) * 1e-9
    except (TypeError, ValueError, AttributeError):
        return None
    if not math.isfinite(t):
        return None
    if t == 0.0:
        return None
    age = float(now) - t
    if not math.isfinite(age) or abs(age) > MAX_PLAUSIBLE_FRAME_AGE_S:
        return None
    return age


def motion_direction_for(linear, angular, threshold=0.0):
    """Select the motion direction for the direction gate.
    为运动方向门选择方向。

    When the linear speed magnitude is at most the threshold, positive
    angular velocity selects left and negative angular velocity selects right.
    Angular velocity is in rad/s and follows REP-103: counter-clockwise is positive.
    当线速度绝对值不大于阈值时，正角速度选择左侧，负角速度选择右侧。
    角速度单位为 rad/s，遵循 REP-103：逆时针为正。

    Otherwise, positive linear speed selects front and negative selects rear.
    Zero linear and angular speeds select front.
    其他情况下，正线速度选择前方，负线速度选择后方。
    线速度和角速度均为零时选择前方。
    """
    try:
        lin = float(linear)
        ang = float(angular)
    except (TypeError, ValueError):
        return 'front'
    if abs(lin) <= threshold:
        # Current firmware uses positive angular velocity for counter-clockwise rotation.
        # 当前固件以逆时针角速度为正；实际方向待上机验证。
        if ang > 0.0:
            return 'left'
        if ang < 0.0:
            return 'right'
        return 'front'
    return 'front' if lin > 0.0 else 'rear'


def heading_correction(ref_yaw, yaw, gain, max_cmd, deadband, integral=0.0):
    """Calculate the PI heading correction in rad/s.
    计算航向 PI 修正量，单位为 rad/s。

    The heading error is reference minus yaw. A positive error requests a
    counter-clockwise turn, following REP-103. The proportional term is zero
    inside the deadband. The caller maintains the integral term, and the
    result is clamped to +/- max_cmd.
    航向误差为基准航向减去当前航向。正误差请求逆时针转向，遵循 REP-103。
    死区内的比例项为零。调用方维护积分项，结果限制在 +/- max_cmd 内。

    The previously tuned gains have not been verified with the current
    firmware and wiring.
    旧调参值尚未在当前固件和接线下验证。
    """
    err = wrap_angle(ref_yaw - yaw)
    cmd = integral
    if abs(err) > deadband:
        cmd += gain * err
    if cmd > max_cmd:
        cmd = max_cmd
    elif cmd < -max_cmd:
        cmd = -max_cmd
    return cmd, err


def _extract_state(values):
    """从诊断的 KeyValue 列表里取 state。

    返回状态字符串；以下情况返回空串，由上层判为不可信：
      - 没有 state 键；
      - state 值为空或全是空白；
      - 出现多个 state 键且取值不一致。
    重复但取值相同视为一条，不算冲突。
    """
    found = [kv.value for kv in values
             if getattr(kv, 'key', '') == 'state']
    if not found:
        return ''
    cleaned = {str(v).strip() for v in found}
    if len(cleaned) != 1:
        return ''
    value = cleaned.pop()
    return value