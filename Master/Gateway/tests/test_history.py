"""Unit tests for the JSONL capture history.
JSONL 抓拍历史的单元测试。
"""

import json

import pytest

from Gateway.app.history import CaptureHistory


def test_append_and_recent_returns_newest_first(tmp_path):
    """Return newest records first while persisting every append.
    按最新优先返回记录，并持久化每次追加。
    """
    history = CaptureHistory(tmp_path / 'history.jsonl', max_memory=2)
    history.append({'capture_id': 'one'})
    history.append({'capture_id': 'two'})
    history.append({'capture_id': 'three'})
    assert [item['capture_id'] for item in history.recent(10)] == ['three', 'two']
    assert history.get('two') == {'capture_id': 'two'}
    assert history.get('missing') is None


def test_history_reloads_persisted_records(tmp_path):
    """Reload records from disk on a fresh instance.
    在全新实例上从磁盘重新加载记录。
    """
    path = tmp_path / 'history.jsonl'
    CaptureHistory(path).append({'capture_id': 'persisted'})
    reloaded = CaptureHistory(path)
    assert reloaded.count() == 1
    assert reloaded.recent(1)[0]['capture_id'] == 'persisted'


def test_history_tolerates_corrupt_lines(tmp_path):
    """Skip truncated JSON lines instead of failing startup.
    跳过截断的 JSON 行，而不是让启动失败。
    """
    path = tmp_path / 'history.jsonl'
    path.write_text(
        json.dumps({'capture_id': 'good'}) + '\n{broken\n',
        encoding='utf-8')
    history = CaptureHistory(path)
    assert history.count() == 1
    assert history.recent(1)[0]['capture_id'] == 'good'


def test_failed_disk_append_does_not_publish_or_evict_history(tmp_path):
    path = tmp_path / 'history.jsonl'
    history = CaptureHistory(path, max_memory=1)
    history.append({'capture_id': 'stored'})
    path.rename(tmp_path / 'saved.jsonl')
    path.mkdir()

    with pytest.raises(OSError):
        history.append({'capture_id': 'failed'})

    assert history.recent() == [{'capture_id': 'stored'}]
    assert history.get('failed') is None


def test_history_keeps_its_own_record_after_append_and_reads(tmp_path):
    history = CaptureHistory(tmp_path / 'history.jsonl')
    record = {'capture_id': 'one', 'defects': [{'label': 'person'}]}
    returned = history.append(record)
    returned['defects'][0]['label'] = 'changed by append caller'
    record['defects'][0]['label'] = 'changed by caller'
    history.recent()[0]['defects'][0]['label'] = 'changed by reader'
    history.get('one')['defects'].clear()

    expected = {'capture_id': 'one', 'defects': [{'label': 'person'}]}
    assert history.get('one') == expected
    assert CaptureHistory(history.path).get('one') == expected


@pytest.mark.parametrize('separator', [b'\n', b'\r\n', b'\r'])
def test_reload_and_append_enforce_the_same_recent_window(tmp_path, separator):
    path = tmp_path / 'history.jsonl'
    path.write_bytes(separator.join((b'{"capture_id":"old"}',
                                     b'{"capture_id":"repeated","version":1}',
                                     b'{"capture_id":"repeated","version":2}', b'')))
    history = CaptureHistory(path, max_memory=2)

    assert history.recent(0) == []
    assert history.count() == 2
    assert history.get('old') is None
    assert history.get('repeated')['version'] == 2
    history.append({'capture_id': 'new'})
    assert history.recent() == CaptureHistory(path, max_memory=2).recent()


def test_large_history_limits_remain_valid(tmp_path):
    history = CaptureHistory(tmp_path / 'history.jsonl', max_memory=10**30)
    history.append({'capture_id': 'one'})
    assert history.recent(limit=10**30) == [{'capture_id': 'one'}]


@pytest.mark.parametrize('tail, expected', [
    (b'{"capture_id":"old"}', ['new', 'old']),
    (b'{"capture_id":"\xe4\xbd', ['new']),
])
def test_persisted_append_starts_a_new_record_after_unterminated_tail(tmp_path, tail, expected):
    path = tmp_path / 'history.jsonl'
    path.write_bytes(tail)
    CaptureHistory(path).append({'capture_id': 'new'})

    assert [item['capture_id'] for item in CaptureHistory(path).recent()] == expected
