"""End-to-end: arbitration + encoding + in-memory fake serial + in-repo v3 firmware.
端到端：仲裁 + 编码 + 内存假串口 + 仓内真实 v3 固件。

仅保留基于仓内 ``fw_v3_harness``（读本仓 ``App/protocol/protocol_v3.c``）的用例；
原依赖宿主机外部固件树（硬编码绝对路径）的旧基线对比用例已删除。
"""
import pytest
import fw_v3_harness

from c50c_uart3.chassis_cmd import encode_speed_frame
from sim_confirm import mark_chain_clean, new_receipt as _new_receipt

_SIM = _new_receipt('test_end_to_end')

ZERO = encode_speed_frame(0.0, 0.0, 0.0)


CHAIN_CLOCK = [100.0]


@pytest.fixture(autouse=True)
def _reset_clock():
    CHAIN_CLOCK[0] = 100.0
    yield


def test_stop_request_drives_firmware_to_still(chain):
    from c50c_uart3.chassis_cmd.session import encode_session_ack

    firmware = fw_v3_harness.V3Firmware.start()
    try:
        firmware.feed_bytes(encode_session_ack(firmware.session))
        chain.firmware_confirm(True)
        mark_chain_clean(chain, receipt=_SIM)
        chain.set_sources(1, 0)
        chain.submit_nav(0.05, 0.0, 0.0, CHAIN_CLOCK[0])
        first = chain.tick(CHAIN_CLOCK[0])
        assert first.is_zero and first.frame == ZERO
        firmware.feed_bytes(first.frame)
        CHAIN_CLOCK[0] += 0.02
        moving = chain.tick(CHAIN_CLOCK[0])
        assert not moving.is_zero
        firmware.feed_bytes(moving.frame)
        assert firmware.state.vx == pytest.approx(0.05)
        chain.set_stop(True)
        for _ in range(6):
            CHAIN_CLOCK[0] += 0.02
            rec = chain.tick(CHAIN_CLOCK[0])
            assert rec.is_zero and rec.frame[1] == 0x02
            firmware.feed_bytes(rec.frame)
            assert firmware.state.safe_stop == 1 and firmware.state.vx == 0.0
        assert chain.counts['dropped_stop'] >= 1
        assert chain.nonzero_frames()
    finally:
        firmware.close()