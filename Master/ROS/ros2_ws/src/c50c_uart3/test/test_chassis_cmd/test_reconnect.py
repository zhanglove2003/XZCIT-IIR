"""Reconnect/restart: keep pure-logic and in-repo v3 cases; drop external harness cases.
重连与重启：保留纯逻辑与仓内 v3 用例；依赖宿主机外部固件树的旧基线用例已删除。

删除原因：``fw_parser_harness`` / ``fw_ack_harness`` 把固件源目录硬编码为
宿主机外部 worktree 绝对路径，在干净环境/CI 必然 FileNotFoundError。
"""
from c50c_uart3.chassis_cmd import encode_speed_frame
from c50c_uart3.chassis_cmd.arbiter import Arbiter, ZeroReason
from sim_confirm import TEST_SAFETY_MAX_AGE_S, grant_safety

ZERO = encode_speed_frame(0.0, 0.0, 0.0)


def zero(seq: int = 0) -> bytes:
    """协议 v3 的零速帧：buffer[2] = 0x80 | 序号。"""
    return encode_speed_frame(0.0, 0.0, 0.0, seq=seq)


def test_residue_delays_but_does_not_starve_v3_authorisation():
    """v3 固件模型：残帧只吞掉一帧，随后重新对齐并接纳零速帧。

    旧断言（"残帧 2..10 字节时连续零速帧永远无法重新授权"）来自改造前的
    解析器模型，那里没有会话门；v3 的真实 ``chassis_ack.c`` 在每帧做帧头/
    帧尾/BCC 校验，错位帧只是被计数剔除，下一帧即恢复对齐。
    """
    import fw_v3_harness
    from c50c_uart3.chassis_cmd.session import encode_session_ack

    atomic = fw_v3_harness.V3Firmware.start()
    try:
        atomic.feed_bytes(encode_session_ack(atomic.session))
        atomic.feed_bytes(zero(0))
        assert atomic.state.armed is True
        assert atomic.state.accept == 1
    finally:
        atomic.close()

    for residue in range(1, 11):
        model = fw_v3_harness.V3Firmware.start()
        try:
            model.feed_bytes(encode_session_ack(model.session))
            model.feed_bytes(bytes([0x7B] + [0x00] * (residue - 1)))
            for seq in range(20):
                model.feed_bytes(zero(seq))
            st = model.state
            assert st.armed is True, f'残帧 {residue} 字节：对齐后应重新授权'
            assert st.accept >= 19, f'残帧 {residue} 字节：接纳计数 {st.accept}'
            assert st.no_session == 0 and st.no_seq == 0
        finally:
            model.close()


def test_repeated_zero_does_not_authorise_nonzero_after_reconnect(clock):
    """桥侧：重连后即使连续送零速，也绝不放行非零。"""
    a = Arbiter(nav_timeout_s=0.3, nav_cmd_max_age_s=0.5,
                safety_max_age_s=TEST_SAFETY_MAX_AGE_S)
    grant_safety(a)
    a.on_publisher_count(1, 0)
    a.on_firmware_confirm(True)
    a.mark_receiver_clean(simulated=True)  # 第五轮：干净接收端
    a.on_nav_cmd(0.05, 0.0, 0.0, clock())
    assert a.evaluate(clock()).is_zero        # 首帧零速（桥启动规则）
    assert not a.evaluate(clock()).is_zero    # 重连前是放行的
    a.on_serial_reconnect()
    a.on_nav_cmd(0.05, 0.0, 0.0, clock())     # 重连后仍有命令流
    for _ in range(20):
        clock.advance(0.02)
        d = a.evaluate(clock())
        # 重连使旧接收证据失效：不发送任何帧。
        assert d.is_zero
        assert d.frame is None
        assert d.zero_reason is ZeroReason.RECEIVER_UNKNOWN
    assert a._counts['reconnect_events'] == 1


def test_write_success_after_reconnect_is_not_confirmation(clock):
    """写入返回成功不能解除禁非零（本轮方案的核心安全点）。"""
    a = Arbiter(safety_max_age_s=TEST_SAFETY_MAX_AGE_S)
    grant_safety(a)
    a.on_publisher_count(1, 0)
    a.on_firmware_confirm(True)
    a.mark_receiver_clean(simulated=True)  # 第五轮：干净接收端
    a.on_serial_reconnect()
    a.on_nav_cmd(0.05, 0.0, 0.0, clock())
    a.on_write_result(True)
    assert a.evaluate(clock()).zero_reason is ZeroReason.RECEIVER_UNKNOWN


def test_bridge_restart_clears_state_and_requires_zero_first(clock):
    """新进程 = 新仲裁器：接收端状态未知，第一条输出必须是"什么都不写"。"""
    old = Arbiter(safety_max_age_s=TEST_SAFETY_MAX_AGE_S)
    grant_safety(old)
    old.on_publisher_count(1, 0)
    old.on_firmware_confirm(True)
    old.mark_receiver_clean(simulated=True)  # 第五轮：干净接收端
    old.on_nav_cmd(0.05, 0.0, 0.0, clock())
    assert old.evaluate(clock()).is_zero      # 首帧零速
    assert not old.evaluate(clock()).is_zero

    new = Arbiter(safety_max_age_s=TEST_SAFETY_MAX_AGE_S)
    grant_safety(new)
    new.on_publisher_count(1, 0)
    new.on_nav_cmd(0.05, 0.0, 0.0, clock())   # 消息流仍在
    d = new.evaluate(clock())
    # 第五轮改判：重启后接收端可能仍有残帧，桥保持静默（不写字节）
    assert d.is_zero and d.frame is None
    assert d.zero_reason is ZeroReason.RECEIVER_UNKNOWN
    assert new._counts['restarts'] == 1