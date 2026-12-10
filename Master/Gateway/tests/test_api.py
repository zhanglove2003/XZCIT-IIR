"""End-to-end tests for the FastAPI inspection gateway using synthetic captures.
使用合成抓拍验证 FastAPI 巡检业务网关的端到端测试。
"""

import pytest
from fastapi.testclient import TestClient

from Gateway.app.history import CaptureHistory
from Gateway.app.main import create_app
from Gateway.app.models import CaptureRecord
from Gateway.app.ota_state import StateCollector
from Gateway.app.settings import Settings


AUTH_HEADERS = {'Authorization': 'Bearer test-token'}


@pytest.fixture
def client(tmp_path):
    """Create a TestClient backed by the synthetic capture backend.
    创建由合成抓拍后端支撑的 TestClient。
    """
    settings = Settings(
        backend='fake',
        media_dir=tmp_path / 'media',
        history_file=tmp_path / 'history.jsonl',
        admin_token='test-token',
    )
    app = create_app(settings, ota_state_factory=StateCollector)
    with TestClient(app) as test_client:
        yield test_client


def test_capture_persists_record_and_serves_media(client):
    """Capture, fetch media, latest, history, and detail endpoints.
    验证抓拍、媒体访问、最新记录、历史与详情端点。
    """
    response = client.post('/api/inspection/capture', json={
        'inspection_point': 'A-01', 'source': 'manual', 'archive': True,
    }, headers=AUTH_HEADERS)
    assert response.status_code == 200
    record = response.json()
    assert record['defect_count'] == 2
    assert all(item['label'] == 'person' for item in record['defects'])
    assert record['severity'] == 'high'
    assert record['inspection_point'] == 'A-01'
    assert record['annotated_url'].startswith('/media/')

    media = client.get(record['annotated_url'])
    assert media.status_code == 200
    assert b'<svg' in media.content

    latest = client.get('/api/inspection/latest').json()
    assert latest['capture_id'] == record['capture_id']

    history = client.get('/api/inspection/history?limit=10').json()
    assert history['count'] == 1
    assert history['items'][0]['capture_id'] == record['capture_id']

    detail = client.get(f"/api/inspection/{record['capture_id']}")
    assert detail.status_code == 200
    assert detail.json()['capture_id'] == record['capture_id']


def test_capture_requires_valid_admin_token(client):
    """Reject capture writes without a valid Bearer token while keeping read routes open.
    未携带有效 Bearer 令牌时拒绝抓拍写请求（401），同时保持只读查询端点可访问。
    """
    assert client.post('/api/inspection/capture', json={
        'inspection_point': 'A-01', 'source': 'manual',
    }).status_code == 401
    assert client.post('/api/inspection/capture', json={
        'inspection_point': 'A-01', 'source': 'manual',
    }, headers={'Authorization': 'Bearer wrong'}).status_code == 401
    assert client.get('/api/inspection/latest').status_code == 200
    assert client.get('/api/inspection/history').status_code == 200


def test_capture_rejects_unencodable_configured_admin_token(tmp_path):
    settings = Settings(backend='fake', media_dir=tmp_path, admin_token='broken\udcff')
    app = create_app(settings, ota_state_factory=StateCollector)
    with TestClient(app, raise_server_exceptions=False) as client:
        response = client.post('/api/inspection/capture', json={}, headers=AUTH_HEADERS)
        assert response.status_code == 401
        assert response.json() == {'detail': 'ADMIN_AUTH_REQUIRED'}
        assert response.headers['WWW-Authenticate'] == 'Bearer'
        assert client.get('/api/inspection/history').json() == {'items': [], 'count': 0}


@pytest.mark.parametrize('failure', ['collector startup', 'collector shutdown'])
def test_capture_backend_closes_when_telemetry_lifecycle_fails(tmp_path, failure):
    events = []

    class CaptureBackend:
        def close(self):
            events.append('capture closed')

    class Collector(StateCollector):
        def close(self):
            events.append('collector closed')
            raise ValueError(failure)

    def create_collector():
        if failure == 'collector startup':
            raise ValueError(failure)
        return Collector()

    app = create_app(Settings(media_dir=tmp_path), backend_factory=lambda _: CaptureBackend(),
                     ota_state_factory=create_collector)
    with pytest.raises(ValueError, match=failure), TestClient(app):
        pass

    expected = ['capture closed']
    if failure == 'collector shutdown':
        expected.insert(0, 'collector closed')
    assert events == expected


def test_capture_media_alias_serves_caddy_prefix(client):
    """Serve archived media through the Caddy /captures/* compatibility prefix.
    通过 Caddy /captures/* 兼容前缀提供归档媒体。
    """
    record = client.post('/api/inspection/capture', json={
        'inspection_point': 'C-03', 'source': 'patrol',
    }, headers=AUTH_HEADERS).json()
    primary = client.get(record['annotated_url'])
    alias = client.get(record['annotated_url'].replace('/media/', '/captures/'))
    assert primary.status_code == alias.status_code == 200
    assert primary.content == alias.content
    assert primary.headers['content-type'] == alias.headers['content-type']

    operation = client.get('/openapi.json').json()['paths']['/captures/{filename}']['get']
    assert operation['operationId'] == 'capture_media_captures__filename__get'
    assert operation['summary'] == 'Capture Media'
    assert operation['description'] == (
        "Compatibility alias for Caddy's /captures/* reverse-proxy prefix.\n"
        'Caddy /captures/* 反代前缀的兼容媒体路由。'
    )
    assert client.app.url_path_for('capture_media', filename='capture.svg') == '/captures/capture.svg'


def test_missing_capture_and_media_return_404(client):
    """Reject missing records and unsafe media names.
    拒绝不存在的记录与不安全的媒体名称。
    """
    assert client.get('/api/inspection/no-such-capture').status_code == 404
    assert client.get('/media/not-exist.svg').status_code == 404
    assert client.get('/media/..%2Fsecret').status_code == 404


def test_health_reports_synthetic_backend(client):
    """Expose backend readiness through the health endpoint.
    通过健康端点暴露后端就绪状态。
    """
    payload = client.get('/healthz').json()
    assert payload['status'] == 'ok'
    assert payload['backend']['backend'] == 'fake'
    assert payload['backend']['ready'] is True


def test_websocket_receives_snapshot_and_alert(client):
    """Receive the initial snapshot and a live alert after a capture.
    接收初始快照以及抓拍后的实时告警。
    """
    with client.websocket_connect('/ws/inspection') as websocket:
        snapshot = websocket.receive_json()
        assert snapshot['t'] == 'inspection_snapshot'
        response = client.post('/api/inspection/capture', json={
            'inspection_point': 'B-02', 'source': 'manual',
        }, headers=AUTH_HEADERS)
        assert response.status_code == 200
        alert = websocket.receive_json()
        assert alert['t'] == 'inspection_alert'
        assert alert['record']['inspection_point'] == 'B-02'


def test_failed_history_append_does_not_publish_capture(client, monkeypatch):
    original = CaptureHistory.append

    def fail_append(self, record):
        raise OSError('history unavailable')

    with client.websocket_connect('/ws/inspection') as websocket:
        assert websocket.receive_json()['items'] == []
        monkeypatch.setattr(CaptureHistory, 'append', fail_append)
        failed = client.post('/api/inspection/capture', json={'inspection_point': 'failed'}, headers=AUTH_HEADERS)
        assert failed.status_code == 503
        assert failed.json() == {'detail': 'history unavailable'}
        assert client.get('/api/inspection/latest').json() == {}

        monkeypatch.setattr(CaptureHistory, 'append', original)
        saved = client.post('/api/inspection/capture', json={'inspection_point': 'saved'}, headers=AUTH_HEADERS)
        assert saved.status_code == 200, saved.text
        assert websocket.receive_json() == {'t': 'inspection_alert', 'record': saved.json()}
        assert client.get('/api/inspection/history').json()['items'] == [saved.json()]


def test_gateway_archives_backend_records_once(tmp_path):
    class CaptureOnlyBackend:
        def capture(self, request):
            return CaptureRecord(capture_id='capture-1', created_at='2026-12-09T00:00:00Z',
                                 inspection_point=request.inspection_point)

        def health(self):
            return {'ready': True}

        def close(self):
            pass

    settings = Settings(media_dir=tmp_path / 'media', history_file=tmp_path / 'history.jsonl',
                        admin_token='test-token')
    backend = CaptureOnlyBackend()
    app = create_app(settings, backend_factory=lambda *_: backend, ota_state_factory=StateCollector)
    with TestClient(app) as client:
        saved = client.post('/api/inspection/capture', json={'inspection_point': 'E-01'}, headers=AUTH_HEADERS)
        assert saved.status_code == 200, saved.text
        assert client.get('/api/inspection/history').json() == {'count': 1, 'items': [saved.json()]}
    assert len(settings.history_file.read_text(encoding='utf-8').splitlines()) == 1
