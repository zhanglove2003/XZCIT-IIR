"""Pure payload builders for the C50C UART3 ROS node (no rclpy message types).

Extracted from ``uart3_node.py`` so the node only owns publishers/timers and
message construction; chassis diagnostics field assembly, safety status
derivation and ultrasonic range conversion stay pure and testable.

从 ``uart3_node.py`` 提取的纯载荷组装函数（不依赖 rclpy 消息类型）：底盘诊断
字段、安全状态推导与超声测距换算；节点只负责构造消息并发布。
"""


def build_chassis_diagnostics_values(frame, frames_accepted, candidates_rejected):
    """Assemble chassis diagnostic key/value pairs from one status frame.
    由一帧状态数据组装底盘诊断键值对。
    """
    values = {
        'raw_frame_hex': frame.frame_bytes.hex(),
        'parser_frames_accepted_total': frames_accepted,
        'parser_candidates_rejected_total': candidates_rejected,
        'voltage_mv': frame.voltage_mv,
        'vx_mm_s': frame.chassis_velocity_mm_s[0],
        'vy_mm_s': frame.chassis_velocity_mm_s[1],
        'yaw_rate_mrad_s': frame.chassis_yaw_rate_mrad_s,
        'stop_flag': frame.stop_flag,
    }
    for name, value in zip('abcd', frame.encoder_counts):
        values[f'encoder_{name}_reported'] = value
    for channel, value in enumerate(frame.pwm_counts, start=1):
        values[f'pwm_ch{channel}'] = value
    values['ultrasonic_front_mm'] = frame.ultrasonic_front_mm
    return values


def build_safety_status(frame):
    """Derive diagnostic level/message/values from the status stop flag.

    ``DiagnosticStatus.level`` is a one-byte field (bytes), so the derived level
    is returned as ``bytes([0/1/2])`` matching the real message constant type.
    ``DiagnosticStatus.level`` 是单字节字段（bytes），因此等级按真实消息常量类型
    返回 ``bytes([0/1/2])``。
    """
    stop_flag = int(frame.stop_flag)
    if stop_flag & 0x02:
        level = bytes([2])
        message = 'SOS active'
    elif stop_flag != 0:
        level = bytes([1])
        message = 'Chassis safety stop'
    else:
        level = bytes([0])
        message = 'OK'
    values = [
        ('stop_flag', str(stop_flag)),
        ('sos_active', str(bool(stop_flag & 0x02)).lower()),
        ('pe4_estop', str(bool(stop_flag & 0x01)).lower()),
        ('uart_timeout', str(bool(stop_flag & 0x04)).lower()),
        ('undervoltage', str(bool(stop_flag & 0x08)).lower()),
        ('d50a_fault', str(bool(stop_flag & 0x10)).lower()),
        ('voltage_mv', str(frame.voltage_mv)),
    ]
    return level, message, values


def ultrasonic_range_m(frame, max_range_m):
    """Convert the 50-byte frame ultrasonic field to metres.

    ``0xFFFF`` means no echo/stale and maps to ``max_range_m`` (clear path).
    将 50 字节状态帧的前置超声字段换算为米；``0xFFFF`` 映射为量程上限。
    """
    if frame.ultrasonic_front_mm == 0xFFFF:
        return max_range_m
    return frame.ultrasonic_front_mm / 1000.0