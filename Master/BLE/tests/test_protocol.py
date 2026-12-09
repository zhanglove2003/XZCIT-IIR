"""Unit tests for ``BLE.app.protocol`` framing, UUIDs and payload codecs.
``BLE.app.protocol`` 分片、UUID 与报文编解码的单元测试。
"""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from BLE.app.protocol import (
    BLE_PROTO_VER,
    CHAR_PROV_RESULT_UUID,
    CHAR_STATUS_UUID,
    CHAR_WIFI_CONFIG_UUID,
    CHAR_WIFI_SCAN_UUID,
    SERVICE_UUID,
    ChunkAssembler,
    FragmentError,
    InvalidJson,
    PayloadTooLarge,
    advertise_name,
    encode_result,
    encode_scan,
    encode_status,
    parse_config,
    sort_scan,
)


def _feed_error(assembler: ChunkAssembler, chunk: bytes, expected_type, message: str) -> None:
    with pytest.raises(expected_type) as excinfo:
        assembler.feed(chunk)
    assert str(excinfo.value) == message


def test_gatt_uuid_constants_match_contract():
    assert SERVICE_UUID == '5f0c0001-9d2a-4e6b-8c3f-0a1b2c3d4e5f'
    assert CHAR_STATUS_UUID == '5f0c0002-9d2a-4e6b-8c3f-0a1b2c3d4e5f'
    assert CHAR_WIFI_SCAN_UUID == '5f0c0003-9d2a-4e6b-8c3f-0a1b2c3d4e5f'
    assert CHAR_WIFI_CONFIG_UUID == '5f0c0004-9d2a-4e6b-8c3f-0a1b2c3d4e5f'
    assert CHAR_PROV_RESULT_UUID == '5f0c0005-9d2a-4e6b-8c3f-0a1b2c3d4e5f'
    assert BLE_PROTO_VER == 1


def _android_fragment_cases():
    fixture = Path(__file__).with_name('fixtures') / 'ble-fragments.tsv'
    for line in fixture.read_text(encoding='ascii').splitlines():
        name, _mtu, payload, fragments = line.split('\t')
        yield pytest.param(bytes.fromhex(payload), [bytes.fromhex(fragment) for fragment in fragments.split()], id=name)


@pytest.mark.parametrize('payload, fragments', list(_android_fragment_cases()))
def test_feed_reassembles_android_fragments(payload, fragments):
    assembler = ChunkAssembler()
    for fragment in fragments[:-1]:
        assert assembler.feed(fragment) is None
    assert assembler.feed(fragments[-1]) == payload


def test_feed_is_usable_again_after_last_chunk():
    assembler = ChunkAssembler(max_payload=64)
    assert assembler.feed(b'\x00first') == b'first'
    assert assembler.feed(b'\x00second') == b'second'


def test_feed_empty_chunk_raises_fragment_error():
    _feed_error(ChunkAssembler(), b'', FragmentError, 'empty fragment')


def test_feed_invalid_flag_raises_fragment_error():
    _feed_error(ChunkAssembler(), b'\x02{}', FragmentError, 'invalid fragment flag')


def test_feed_missing_body_raises_fragment_error():
    _feed_error(ChunkAssembler(), b'\x01', FragmentError, 'empty fragment body')


def test_feed_oversized_accumulation_raises_and_resets_buffer():
    assembler = ChunkAssembler(max_payload=4)
    assert assembler.feed(b'\x01abc') is None
    _feed_error(assembler, b'\x00de', PayloadTooLarge, 'payload too large')
    # A rejected write must not poison the next payload.
    # 被拒绝的写入不得污染下一次载荷。
    assert assembler.feed(b'\x00xy') == b'xy'


def test_feed_single_chunk_exceeding_limit_raises():
    assembler = ChunkAssembler(max_payload=1)
    _feed_error(assembler, b'\x00ab', PayloadTooLarge, 'payload too large')


def test_max_payload_floor_is_one_byte():
    assembler = ChunkAssembler(max_payload=0)
    assert assembler.feed(b'\x00a') == b'a'


def test_reset_drops_partial_buffer():
    assembler = ChunkAssembler(max_payload=64)
    assert assembler.feed(b'\x01partial') is None
    assembler.reset()
    assert assembler.feed(b'\x00fresh') == b'fresh'


def test_encode_status_is_compact_utf8_json():
    payload = encode_status({'hostname': '小车', 'ble_proto_ver': 1})
    assert payload == '{"hostname":"小车","ble_proto_ver":1}'.encode('utf-8')
    assert b' ' not in payload


def test_encode_scan_wraps_networks_key():
    payload = encode_scan([{'ssid': 'IIR-AP', 'signal': 82}])
    assert json.loads(payload) == {'networks': [{'ssid': 'IIR-AP', 'signal': 82}]}


def test_encode_result_returns_compact_object():
    payload = encode_result({'state': 'failed', 'error': 'unauthorized'})
    assert payload == b'{"state":"failed","error":"unauthorized"}'


def test_parse_config_returns_dict():
    assert parse_config(b'{"ssid":"IIR-AP","password":"S3cretPass"}') == {
        'ssid': 'IIR-AP',
        'password': 'S3cretPass',
    }


def test_parse_config_rejects_malformed_json():
    with pytest.raises(InvalidJson) as excinfo:
        parse_config(b'{"ssid":')
    assert str(excinfo.value) == 'invalid json'


def test_parse_config_rejects_non_utf8_bytes():
    with pytest.raises(InvalidJson) as excinfo:
        parse_config(b'\xff\xfe{}')
    assert str(excinfo.value) == 'invalid json'


def test_parse_config_requires_json_object():
    with pytest.raises(InvalidJson) as excinfo:
        parse_config(b'["ssid"]')
    assert str(excinfo.value) == 'config must be a json object'


def test_sort_scan_orders_by_signal_and_truncates():
    entries = [
        {'ssid': 'weak', 'signal': 10},
        {'ssid': 'strong', 'signal': 90},
        {'ssid': 'string', 'signal': '42'},
        {'ssid': 'none', 'signal': None},
        {'ssid': 'garbage', 'signal': 'bad'},
    ]
    ordered = sort_scan(entries, limit=4)
    assert [item['ssid'] for item in ordered] == ['strong', 'string', 'weak', 'none']


def test_sort_scan_default_limit_is_fifteen():
    entries = [{'ssid': f'net{index}', 'signal': index} for index in range(20)]
    ordered = sort_scan(entries)
    assert len(ordered) == 15
    assert ordered[0]['signal'] == 19
    assert ordered[-1]['signal'] == 5


def test_sort_scan_negative_limit_returns_empty():
    assert sort_scan([{'ssid': 'a', 'signal': 1}], limit=-3) == []


def test_advertise_name_short_hostname_is_unchanged():
    assert advertise_name('orangepi') == 'XZCIT-IIR-orangepi'


def test_advertise_name_truncates_multibyte_safely():
    # Header is 10 bytes, so exactly two 3-byte characters fit into 16 bytes.
    # 头部占 10 字节，16 字节内恰好容纳两个 3 字节汉字。
    name = advertise_name('车' * 10, max_bytes=16)
    assert name == 'XZCIT-IIR-车车'
    assert len(name.encode('utf-8')) == 16


def test_advertise_name_with_empty_hostname_returns_header():
    assert advertise_name('') == 'XZCIT-IIR-'


def test_advertise_name_respects_custom_header():
    assert advertise_name('pi', header='IIR-', max_bytes=8) == 'IIR-pi'
