"""FastAPI application for the XZCIT-IIR inspection gateway.
XZCIT-IIR 巡检业务网关的 FastAPI 应用。
"""

from __future__ import annotations

import ipaddress
import logging
import threading

from contextlib import ExitStack, asynccontextmanager
from pathlib import Path

from fastapi import Depends, FastAPI, Header, HTTPException, Request, WebSocket
from fastapi.concurrency import run_in_threadpool
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse

from iir_common.http_auth import verify_admin_bearer
from iir_common.websocket import WebSocketBroadcast

from .backends import build_backend
from .history import CaptureHistory
from .models import CaptureRecord, CaptureRequest, HistoryPage
from .settings import Settings
from .ota_state import RosStateCollector, StateCollector

_MEDIA_TYPES = {
    '.svg': 'image/svg+xml',
    '.jpg': 'image/jpeg',
    '.jpeg': 'image/jpeg',
    '.png': 'image/png',
    '.json': 'application/json',
}


def create_app(settings: Settings | None = None, backend_factory=None, ota_state_factory=None) -> FastAPI:
    """Create the gateway application with injectable settings and backend.
    使用可注入的配置与后端创建网关应用。
    """
    resolved = settings or Settings.from_env()
    resolved.media_dir.mkdir(parents=True, exist_ok=True)
    history = CaptureHistory(resolved.history_file, resolved.max_history)
    factory = backend_factory or build_backend
    capture_backend = factory(resolved)
    capture_lock = threading.Lock()
    manager = WebSocketBroadcast()

    def capture_and_archive(request: CaptureRequest) -> CaptureRecord:
        # Keep capture and history in the same order, and serialize ROS client use.
        # 串行使用 ROS 客户端，使抓拍与历史写入顺序一致。
        with capture_lock:
            record = capture_backend.capture(request)
            history.append(record)
            return record

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        """Release backend resources when the server shuts down.
        服务器关闭时释放后端资源。
        """
        with ExitStack() as cleanup:
            cleanup.callback(capture_backend.close)
            try:
                if ota_state_factory is not None:
                    collector = ota_state_factory()
                else:
                    collector = RosStateCollector(
                        require_charging_status=resolved.require_charging_status)
            except (ImportError, RuntimeError) as exc:
                logging.getLogger(__name__).error('OTA ROS state unavailable: %s', exc)
                collector = StateCollector(
                    require_charging_status=resolved.require_charging_status)
            cleanup.callback(collector.close)
            app.state.ota_state = collector
            yield

    app = FastAPI(
        title='XZCIT-IIR Inspection Gateway',
        version='0.1.0',
        lifespan=lifespan,
    )
    app.add_middleware(
        CORSMiddleware,
        allow_origins=list(resolved.allow_origins),
        allow_credentials=False,
        allow_methods=['*'],
        allow_headers=['*'],
    )

    def authorize(authorization: str | None = Header(default=None)):
        """Require a valid admin Bearer token on write endpoints (fail closed when unconfigured).
        写接口必须携带有效管理员 Bearer 令牌（未配置令牌时默认失败关闭返回 401）。
        """
        verify_admin_bearer(authorization, resolved.admin_token.strip(), detail='ADMIN_AUTH_REQUIRED')

    @app.get('/internal/ota/state')
    async def ota_state(request: Request):
        try:
            loopback = request.client is not None and ipaddress.ip_address(request.client.host).is_loopback
        except ValueError:
            loopback = False
        if not loopback:
            raise HTTPException(status_code=403, detail='Loopback access required')
        state = app.state.ota_state.snapshot()
        if state is None:
            raise HTTPException(status_code=503, detail='OTA telemetry unavailable or stale')
        return state

    @app.get('/healthz')
    async def healthz():
        """Report gateway and capture-backend health.
        报告网关与抓拍后端健康状态。
        """
        backend_health = await run_in_threadpool(capture_backend.health)
        return {
            'status': 'ok',
            'gateway': 'iir-inspection-gateway',
            'backend': backend_health,
            'history_count': history.count(),
        }

    @app.post('/api/inspection/capture', response_model=CaptureRecord, dependencies=[Depends(authorize)])
    async def capture(request: CaptureRequest):
        """Trigger one inspection capture and broadcast the resulting alert.
        触发一次巡检抓拍并广播产生的告警。
        """
        try:
            record = await run_in_threadpool(capture_and_archive, request)
        except Exception as exc:
            logging.getLogger(__name__).error('Inspection capture failed: %s', exc)
            raise HTTPException(status_code=503, detail=str(exc)) from exc
        await manager.broadcast({
            't': 'inspection_alert',
            'record': record.model_dump(),
        })
        return record

    @app.get('/api/inspection/history', response_model=HistoryPage)
    async def history_page(limit: int = 20):
        """Return the newest capture records in reverse chronological order.
        按时间倒序返回最新抓拍记录。
        """
        bounded = max(1, min(int(limit), 200))
        items = await run_in_threadpool(history.recent, bounded)
        return HistoryPage(items=items, count=len(items))

    @app.get('/api/inspection/latest')
    async def latest():
        """Return the newest capture record, or an empty object when none exist.
        返回最新抓拍记录；不存在时返回空对象。
        """
        items = await run_in_threadpool(history.recent, 1)
        return items[0] if items else {}

    @app.get('/api/inspection/{capture_id}')
    async def capture_detail(capture_id: str):
        """Return one capture record by identifier.
        按标识返回一条抓拍记录。
        """
        item = await run_in_threadpool(history.get, capture_id)
        if item is None:
            raise HTTPException(status_code=404, detail='capture not found')
        return item

    @app.get('/media/{filename}')
    async def media(filename: str):
        """Serve archived SVG/JPEG artefacts without allowing path traversal.
        提供归档的 SVG/JPEG 产物，并阻止路径穿越。
        """
        if Path(filename).name != filename or filename.startswith('.'):
            raise HTTPException(status_code=404, detail='not found')
        path = resolved.media_dir / filename
        if not path.is_file():
            raise HTTPException(status_code=404, detail='not found')
        return FileResponse(
            path, media_type=_MEDIA_TYPES.get(path.suffix.lower(), 'application/octet-stream'))

    @app.get('/captures/{filename}')
    async def capture_media(filename: str):
        """Compatibility alias for Caddy's /captures/* reverse-proxy prefix.
        Caddy /captures/* 反代前缀的兼容媒体路由。
        """
        return await media(filename)

    @app.websocket('/ws/inspection')
    async def inspection_socket(websocket: WebSocket):
        """Push snapshots on connect and alerts after every capture.
        连接时推送快照，每次抓拍后推送告警。
        """
        async def snapshot() -> dict:
            items = await run_in_threadpool(history.recent, 1)
            return {'t': 'inspection_snapshot', 'items': items}

        await manager.serve(websocket, snapshot)

    return app
