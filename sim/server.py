"""Run the rosbridge WebSocket server and pace simulation steps in real time."""

import asyncio
from contextlib import suppress
import re
from time import perf_counter

from sim.engine import TICK, Simulator
from sim.diagnostics import RuntimeDiagnostics, TickObservation
from sim.protocol import Bridge

LOCAL_ORIGIN = re.compile(r"http://(?:localhost|127\.0\.0\.1)(?::\d+)?")


class ClientOutbox:
    """Bound a slow subscriber to a fixed number of pending frames."""

    def __init__(self, maxsize=32):
        self.queue = asyncio.Queue(maxsize=maxsize)
        self.overflow = asyncio.Event()
        self.dropped_frames = 0

    def send(self, payload):
        if self.queue.full():
            self.dropped_frames += 1
            self.overflow.set()
            return False
        if self.overflow.is_set():
            self.dropped_frames += 1
            return False
        self.queue.put_nowait(payload)
        return True


async def handle_client(bridge, socket):
    from websockets.exceptions import ConnectionClosed

    if socket.request.path not in ("/", "/rosbridge"):
        await socket.close(code=1008, reason="use / or /rosbridge")
        return
    outbox = ClientOutbox()

    async def writer():
        while True:
            await socket.send(await outbox.queue.get())

    async def reader():
        async for payload in socket:
            bridge.receive(peer, payload)

    peer = bridge.attach(outbox.send)
    tasks = [asyncio.create_task(task()) for task in (reader, writer, outbox.overflow.wait)]
    try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in done:
            with suppress(ConnectionClosed):
                task.result()
    finally:
        bridge.detach(peer)
        bridge.dropped_frames_total = getattr(bridge, "dropped_frames_total", 0) + outbox.dropped_frames
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        if outbox.overflow.is_set():
            await socket.close(code=1013, reason="subscriber is too slow")


async def run(port: int, host: str = "127.0.0.1", *, file_actions=None):
    from websockets.asyncio.server import serve

    simulator = Simulator()
    bridge = Bridge(simulator)
    if file_actions is not None:
        bridge.puppy.file_actions = file_actions
    bridge.dropped_frames_total = 0
    bridge.emit("/tf_static", bridge.static_transforms(0))
    diagnostics = RuntimeDiagnostics()
    emitted_topics = set()
    original_emit = bridge.emit

    def track_emit(topic, payload, **options):
        emitted_topics.add(topic)
        return original_emit(topic, payload, **options)

    bridge.emit = track_emit
    async with serve(
        lambda socket: handle_client(bridge, socket),
        host,
        port,
        origins=[None, LOCAL_ORIGIN],
        max_size=4 * 1024 * 1024,
    ):
        print(f"Python simulator at ws://{host}:{port}", flush=True)
        clock = asyncio.get_running_loop()
        tick_at = clock.time()
        previous_dropped = 0
        while True:
            started = perf_counter()
            emitted_topics.clear()
            bridge.tick()
            outputs = [getattr(peer.send, "__self__", None) for peer in bridge.peers]
            outboxes = [outbox for outbox in outputs if isinstance(outbox, ClientOutbox)]
            dropped = bridge.dropped_frames_total + sum(outbox.dropped_frames for outbox in outboxes)
            diagnostics.observe(TickObservation(
                simulator.ticks, perf_counter() - started, len(bridge.peers),
                sum(outbox.queue.qsize() for outbox in outboxes),
                max(0, dropped - previous_dropped), tuple(sorted(emitted_topics)),
            ))
            previous_dropped = dropped
            if simulator.ticks % 50 == 0:
                bridge.emit("/sim/diagnostics", diagnostics.report())
            interval = TICK / bridge.runtime.rate
            tick_at = max(tick_at + interval, clock.time())
            await asyncio.sleep(max(0, tick_at - clock.time()))
