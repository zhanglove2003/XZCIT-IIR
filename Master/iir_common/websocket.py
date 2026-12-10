"""WebSocket snapshots, broadcasts and keepalive for the HTTP services."""

from __future__ import annotations

import asyncio
import json
from collections.abc import Awaitable, Callable

from starlette.websockets import WebSocket, WebSocketDisconnect


class WebSocketBroadcast:
    """Track live clients and fan out service-owned JSON payloads."""

    def __init__(self) -> None:
        # Membership changes have no suspension points on the owning event loop.
        self._clients: dict[WebSocket, asyncio.Lock] = {}

    async def serve(self, websocket: WebSocket, snapshot: Callable[[], Awaitable[dict]]) -> None:
        """Register for live events and send the snapshot before releasing them."""
        await websocket.accept()
        send_lock = asyncio.Lock()
        try:
            async with send_lock:
                self._clients[websocket] = send_lock
                await websocket.send_json(await snapshot())
            while True:
                try:
                    await asyncio.wait_for(websocket.receive_text(), timeout=20.0)
                except asyncio.TimeoutError:
                    async with send_lock:
                        if self._clients.get(websocket) is not send_lock:
                            return
                        await websocket.send_json({'t': 'ping'})
        except WebSocketDisconnect:
            pass
        finally:
            self._clients.pop(websocket, None)

    async def broadcast(self, payload: dict) -> None:
        """Send the same serialized payload to each client and discard broken ones."""
        text = json.dumps(payload, ensure_ascii=False)
        await asyncio.gather(*(
            self._send(websocket, send_lock, text)
            for websocket, send_lock in self._clients.items()
        ))

    async def _send(self, websocket: WebSocket, send_lock: asyncio.Lock, text: str) -> None:
        async with send_lock:
            if self._clients.get(websocket) is not send_lock:
                return
            try:
                await websocket.send_text(text)
            except Exception:
                self._clients.pop(websocket, None)
