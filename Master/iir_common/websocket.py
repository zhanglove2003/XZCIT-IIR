"""WebSocket snapshots, broadcasts and keepalive for the HTTP services."""

from __future__ import annotations

import asyncio
import json
from collections.abc import Awaitable, Callable

from starlette.websockets import WebSocket, WebSocketDisconnect


class WebSocketBroadcast:
    """Track live clients and fan out service-owned JSON payloads."""

    def __init__(self) -> None:
        self._clients: set[WebSocket] = set()
        self._lock = asyncio.Lock()

    async def serve(self, websocket: WebSocket, snapshot: Callable[[], Awaitable[dict]]) -> None:
        """Register the client before computing its snapshot, then keep it alive."""
        await websocket.accept()
        async with self._lock:
            self._clients.add(websocket)
        try:
            await websocket.send_json(await snapshot())
            while True:
                try:
                    await asyncio.wait_for(websocket.receive_text(), timeout=20.0)
                except asyncio.TimeoutError:
                    await websocket.send_json({'t': 'ping'})
        except WebSocketDisconnect:
            pass
        finally:
            await self._discard(websocket)

    async def broadcast(self, payload: dict) -> None:
        """Send the same serialized payload to each client and discard broken ones."""
        text = json.dumps(payload, ensure_ascii=False)
        async with self._lock:
            targets = list(self._clients)
        for websocket in targets:
            try:
                await websocket.send_text(text)
            except Exception:
                await self._discard(websocket)

    async def _discard(self, websocket: WebSocket) -> None:
        async with self._lock:
            self._clients.discard(websocket)
