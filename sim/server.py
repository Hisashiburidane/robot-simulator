"""Run the rosbridge WebSocket server and pace simulation steps in real time."""

import asyncio
from contextlib import suppress
import re

from sim.engine import TICK, Simulator
from sim.protocol import Bridge

LOCAL_ORIGIN = re.compile(r"http://(?:localhost|127\.0\.0\.1)(?::\d+)?")


async def handle_client(bridge, socket):
    from websockets.exceptions import ConnectionClosed

    if socket.request.path not in ("/", "/rosbridge"):
        await socket.close(code=1008, reason="use / or /rosbridge")
        return
    queue = asyncio.Queue(maxsize=32)
    overflow = asyncio.Event()

    def send(payload):
        if queue.full():
            overflow.set()
        elif not overflow.is_set():
            queue.put_nowait(payload)

    async def writer():
        while True:
            await socket.send(await queue.get())

    async def reader():
        async for payload in socket:
            bridge.receive(peer, payload)

    peer = bridge.attach(send)
    tasks = [asyncio.create_task(task()) for task in (reader, writer, overflow.wait)]
    try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in done:
            with suppress(ConnectionClosed):
                task.result()
    finally:
        bridge.detach(peer)
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        if overflow.is_set():
            await socket.close(code=1013, reason="subscriber is too slow")


async def run(port: int, host: str = "127.0.0.1"):
    from websockets.asyncio.server import serve

    simulator = Simulator()
    bridge = Bridge(simulator)
    bridge.emit("/tf_static", bridge.static_transforms(0))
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
        while True:
            bridge.tick()
            interval = TICK / bridge.runtime.rate
            tick_at = max(tick_at + interval, clock.time())
            await asyncio.sleep(max(0, tick_at - clock.time()))
