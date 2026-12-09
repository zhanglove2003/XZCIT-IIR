"""Contract shared by the inspection and OTA WebSocket routes."""

import asyncio

from starlette.websockets import WebSocketDisconnect

from iir_common.websocket import WebSocketBroadcast


def test_serves_snapshot_and_ping_and_unregisters_on_disconnect():
    async def exercise():
        class Client:
            def __init__(self):
                self.events = []
                self.receives = 0

            async def accept(self):
                self.events.append('accepted')

            async def send_json(self, payload):
                self.events.append(payload)

            async def send_text(self, payload):
                self.events.append(payload)

            async def receive_text(self):
                self.receives += 1
                if self.receives == 1:
                    raise asyncio.TimeoutError
                raise WebSocketDisconnect

        client = Client()
        hub = WebSocketBroadcast()

        async def snapshot():
            await hub.broadcast({'t': 'alert', 'site': '小车'})
            return {'t': 'snapshot'}

        await hub.serve(client, snapshot)
        await hub.broadcast({'t': 'after_disconnect'})
        assert client.events == [
            'accepted', '{"t": "alert", "site": "小车"}', {'t': 'snapshot'}, {'t': 'ping'},
        ]

    asyncio.run(exercise())


def test_failed_broadcast_evicts_only_the_broken_client():
    async def exercise():
        class Client:
            def __init__(self, broken=False):
                self.broken = broken
                self.waiting = asyncio.Event()
                self.release = asyncio.Event()
                self.sends = 0

            async def accept(self):
                pass

            async def send_json(self, payload):
                pass

            async def send_text(self, payload):
                self.sends += 1
                if self.broken:
                    raise OSError('client gone')

            async def receive_text(self):
                self.waiting.set()
                await self.release.wait()
                raise WebSocketDisconnect

        first, second = Client(broken=True), Client()
        hub = WebSocketBroadcast()

        async def snapshot():
            return {'t': 'snapshot'}

        first_task = asyncio.create_task(hub.serve(first, snapshot))
        second_task = asyncio.create_task(hub.serve(second, snapshot))
        try:
            await asyncio.wait_for(first.waiting.wait(), timeout=1)
            await asyncio.wait_for(second.waiting.wait(), timeout=1)
            await hub.broadcast({'t': 'one'})
            await hub.broadcast({'t': 'two'})
            assert first.sends == 1
            assert second.sends == 2
        finally:
            first.release.set()
            second.release.set()
            await asyncio.gather(first_task, second_task)

    asyncio.run(exercise())
