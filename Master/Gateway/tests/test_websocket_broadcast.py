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
            return {'t': 'snapshot'}

        await hub.serve(client, snapshot)
        await hub.broadcast({'t': 'after_disconnect'})
        assert client.events == ['accepted', {'t': 'snapshot'}, {'t': 'ping'}]

    asyncio.run(exercise())


def test_live_event_waits_for_its_snapshot_without_delaying_other_clients():
    async def exercise():
        class Client:
            def __init__(self):
                self.messages = []
                self.receiving = asyncio.Event()
                self.received_event = asyncio.Event()
                self.disconnect = asyncio.Event()

            async def accept(self):
                pass

            async def send_json(self, payload):
                self.messages.append(payload)

            async def send_text(self, payload):
                self.messages.append(payload)
                self.received_event.set()

            async def receive_text(self):
                self.receiving.set()
                await self.disconnect.wait()
                raise WebSocketDisconnect

        hub = WebSocketBroadcast()
        established, connecting = Client(), Client()
        snapshot_started, release_snapshot = asyncio.Event(), asyncio.Event()

        async def established_snapshot():
            return {'t': 'snapshot'}

        async def connecting_snapshot():
            snapshot_started.set()
            await release_snapshot.wait()
            return {'t': 'snapshot'}

        live = '{"t": "alert", "site": "小车"}'
        established_task = asyncio.create_task(hub.serve(established, established_snapshot))
        connecting_task = asyncio.create_task(hub.serve(connecting, connecting_snapshot))
        broadcast_task = None
        try:
            await asyncio.wait_for(established.receiving.wait(), timeout=1)
            await asyncio.wait_for(snapshot_started.wait(), timeout=1)
            broadcast_task = asyncio.create_task(hub.broadcast({'t': 'alert', 'site': '小车'}))
            await asyncio.wait_for(established.received_event.wait(), timeout=1)
            assert established.messages == [{'t': 'snapshot'}, live]
            assert connecting.messages == []
            release_snapshot.set()
            await asyncio.wait_for(broadcast_task, timeout=1)
            assert connecting.messages == [{'t': 'snapshot'}, live]
        finally:
            release_snapshot.set()
            established.disconnect.set()
            connecting.disconnect.set()
            tasks = [established_task, connecting_task]
            if broadcast_task is not None:
                tasks.append(broadcast_task)
            await asyncio.wait_for(asyncio.gather(*tasks), timeout=1)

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
