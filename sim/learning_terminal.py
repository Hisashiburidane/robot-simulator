"""Run the supported learning commands in the persistent Humble container."""

import argparse
from codecs import getincrementaldecoder
import asyncio
from contextlib import suppress
import json
import os
import re
import shlex
import signal

from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed

from sim.learning import DeviceCatalog
from sim.protocol import GRAPH_NAME, message, typename
from sim.ros_names import REMAPS_ENV, parse_remaps
from sim.server import LOCAL_ORIGIN

COMMAND_HELP = """ros2 node list
ros2 topic list [-t]
ros2 topic info NAME [-v]
ros2 topic type NAME
ros2 topic echo [--once] NAME [TYPE] [--qos-reliability best_effort|reliable]
ros2 topic hz NAME
ros2 topic pub --once NAME TYPE 'YAML'
ros2 service list [-t]
ros2 service type NAME
ros2 service call NAME TYPE 'YAML'
ros2 param get NODE PARAMETER
ros2 param set NODE PARAMETER VALUE
ros2 action list [-t]
ros2 action send_goal NAME TYPE 'YAML' [--feedback]
持续订阅可用 Ctrl+C 中断。执行折跃目标时，Ctrl+C 向 Action 服务器发送取消请求。"""


def checked_argv(command):
    if not isinstance(command, str) or not command.strip() or len(command) > 8192:
        raise ValueError("请输入 8192 字符以内的命令")
    if "\0" in command:
        raise ValueError("命令不能包含空字符")
    try:
        command.encode("utf-8")
    except UnicodeEncodeError:
        raise ValueError("命令包含无效的 Unicode 字符") from None
    argv = shlex.split(command)
    match argv:
        case ["ros2", group, "list", *flags] if group in ("node", "topic", "service", "action"):
            if not flags or group != "node" and flags == ["-t"]:
                return argv
        case ["ros2", "topic", "info", topic, *flags]:
            if GRAPH_NAME.fullmatch(topic) and flags in ([], ["-v"]):
                return argv
        case ["ros2", ("topic" | "service"), "type", name] | ["ros2", "topic", "hz", name]:
            if GRAPH_NAME.fullmatch(name):
                return argv
        case ["ros2", "topic", "echo", *args]:
            args = args.copy()
            if "--once" in args:
                args.remove("--once")
            if "--qos-reliability" in args:
                index = args.index("--qos-reliability")
                if args[index + 1:index + 2] not in (["best_effort"], ["reliable"]):
                    raise ValueError("请选择受支持的 QoS reliability")
                del args[index:index + 2]
            if len(args) in (1, 2) and GRAPH_NAME.fullmatch(args[0]):
                if len(args) == 2:
                    typename(args[1], "msg")
                return argv
        case ["ros2", "topic", "pub", "--once", name, kind, body] | ["ros2", "service", "call", name, kind, body]:
            # Messages are one inline YAML argument. The native CLI handles field validation.
            if GRAPH_NAME.fullmatch(name) and body.lstrip().startswith("{"):
                typename(kind, "msg" if argv[1] == "topic" else "srv")
                return argv
        case ["ros2", "param", "get", node, key] | ["ros2", "param", "set", node, key, _]:
            if GRAPH_NAME.fullmatch(node) and re.fullmatch(r"[a-zA-Z_][\w.]*", key, re.ASCII):
                if len(argv) == 5 or not argv[5].startswith("--"):
                    return argv
        case ["ros2", "action", "send_goal", action, kind, body, *flags]:
            if GRAPH_NAME.fullmatch(action) and body.lstrip().startswith("{") and flags in ([], ["--feedback"]):
                typename(kind, "action")
                return argv
    raise ValueError("暂不支持该命令。输入 help 查看可用语法。")


def terminal_argv(command):
    return ["help"] if isinstance(command, str) and command.strip() == "help" else checked_argv(command)


class TerminalSession:
    def __init__(self, socket, catalog, slots):
        self.socket = socket
        self.catalog = catalog
        self.slots = slots
        self.task = None
        self.process = None
        self.active_id = None
        self.interrupted = asyncio.Event()
        self.finished_ids = set()

    async def send(self, *args, **event):
        await self.socket.send(message(*args, **event))

    async def serve(self):
        try:
            async for text in self.socket:
                await self.request(text)
        finally:
            await self.close()

    async def request(self, text):
        identifier = None
        try:
            payload = json.loads(text)
            if not isinstance(payload, dict):
                raise ValueError("请求必须是 JSON 对象")
            identifier = payload.get("id")
            if not isinstance(identifier, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,80}", identifier):
                identifier = None
                raise ValueError("命令 ID 无效")
            match payload.get("op"):
                case "catalog":
                    await self.send("catalog", id=identifier, catalog=self.catalog)
                case "interrupt":
                    await self.interrupt(identifier)
                case "validate":
                    terminal_argv(payload.get("command"))
                    await self.send("validated", id=identifier)
                case "execute":
                    await self.execute(identifier, payload.get("command"))
                case _:
                    raise ValueError("未知终端操作")
        except (ValueError, TypeError, RecursionError) as error:
            await self.send("error", id=identifier, message=str(error))

    async def execute(self, request_id, command):
        if self.task and not self.task.done():
            raise ValueError("请先结束当前命令")
        if request_id in self.finished_ids or len(self.finished_ids) >= 1024:
            raise ValueError("命令 ID 已使用或会话历史已满，请重新连接")
        argv = terminal_argv(command)
        if self.slots.locked():
            raise ValueError("终端正在处理其他会话")
        await self.slots.acquire()
        self.finished_ids.add(request_id)
        self.active_id = request_id
        self.interrupted.clear()
        self.task = asyncio.create_task(self.run(request_id, argv))

    async def interrupt(self, request_id):
        if request_id == self.active_id:
            self.interrupted.set()

    async def close(self):
        if self.task:
            await self.interrupt(self.active_id)
            with suppress(ConnectionClosed):
                await self.task

    async def run(self, identifier, argv):
        code = 0
        try:
            await self.send("started", id=identifier, argv=argv)
            if self.interrupted.is_set():
                code = 130
            elif argv == ["help"]:
                await self.send("output", id=identifier, stream="stdout", text=COMMAND_HELP)
            else:
                self.process = await asyncio.create_subprocess_exec(
                    *argv, stdin=asyncio.subprocess.DEVNULL,
                    stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE,
                    env={**os.environ, "PYTHONUNBUFFERED": "1"},
                )
                goal_accepted = asyncio.Event() if argv[1:3] == ["action", "send_goal"] else None
                readers = asyncio.gather(self.stream(identifier, "stdout", self.process.stdout, goal_accepted),
                                         self.stream(identifier, "stderr", self.process.stderr))
                try:
                    code = await self.wait_for_command(identifier, argv, goal_accepted)
                finally:
                    await readers
        except OSError as error:
            code = 127
            await self.send("output", id=identifier, stream="stderr", text=str(error))
        finally:
            if self.process and self.process.returncode is None:
                with suppress(ProcessLookupError):
                    self.process.kill()
                await self.process.wait()
            self.process = None
            self.active_id = None
            self.slots.release()
        reason = "interrupted" if self.interrupted.is_set() else "completed" if code == 0 else "failed"
        await self.send("exit", id=identifier, code=code, reason=reason)

    async def wait_for_command(self, identifier, argv, goal_accepted):
        continuous = goal_accepted is not None or argv[1:3] in (["topic", "echo"], ["topic", "hz"]) and "--once" not in argv
        exited = asyncio.create_task(self.process.wait())
        interrupted = asyncio.create_task(self.interrupted.wait())
        try:
            done, _ = await asyncio.wait((exited, interrupted), return_when=asyncio.FIRST_COMPLETED,
                                         timeout=1800 if continuous else 15)
            if exited in done:
                return exited.result()
            if interrupted in done or goal_accepted is not None:
                if goal_accepted is not None and not goal_accepted.is_set():
                    # Humble installs its cancel handler after receiving the goal handle.
                    ready = asyncio.create_task(goal_accepted.wait())
                    try:
                        await asyncio.wait((ready, exited), timeout=2, return_when=asyncio.FIRST_COMPLETED)
                    finally:
                        ready.cancel()
                        with suppress(asyncio.CancelledError):
                            await ready
                    if exited.done():
                        return exited.result()
                with suppress(ProcessLookupError):
                    self.process.send_signal(signal.SIGINT)
                try:
                    code = await asyncio.wait_for(asyncio.shield(exited), timeout=4 if goal_accepted is not None else 2)
                except asyncio.TimeoutError:
                    with suppress(ProcessLookupError):
                        self.process.kill()
                    await exited
                    code = 130
                if interrupted in done:
                    return code
            else:
                with suppress(ProcessLookupError):
                    self.process.kill()
                await exited
            with suppress(ConnectionClosed):
                await self.send("output", id=identifier, stream="stderr", text="命令超时\n")
            return 124
        finally:
            interrupted.cancel()
            with suppress(asyncio.CancelledError):
                await interrupted

    async def stream(self, identifier, stream, reader, goal_accepted=None):
        decoder = getincrementaldecoder("utf-8")(errors="replace")
        marker = "Goal accepted with ID:"
        tail = ""
        while chunk := await reader.read(4096):
            text = decoder.decode(chunk)
            if goal_accepted is not None and not goal_accepted.is_set():
                combined = tail + text
                if marker in combined:
                    goal_accepted.set()
                tail = combined[-len(marker):]
            if text:
                with suppress(ConnectionClosed):
                    await self.send("output", id=identifier, stream=stream, text=text)
        if text := decoder.decode(b"", final=True):
            with suppress(ConnectionClosed):
                await self.send("output", id=identifier, stream=stream, text=text)


async def run(catalog):
    slots = asyncio.Semaphore(8)

    async def client(socket):
        if socket.request.path != "/learn":
            await socket.close(code=1008, reason="use /learn")
            return
        with suppress(ConnectionClosed):
            await TerminalSession(socket, catalog, slots).serve()

    shutdown = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, shutdown.set)
    async with serve(client, "0.0.0.0", 9190, origins=[None, LOCAL_ORIGIN],
                     max_size=16 * 1024, max_queue=8):
        print("Learning terminal listening on :9190/learn", flush=True)
        await shutdown.wait()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", default="puppypi")
    parser.add_argument("--remaps", default=os.getenv(REMAPS_ENV, ""))
    args = parser.parse_args()
    try:
        catalog = DeviceCatalog().catalog("puppypi", args.namespace, remaps=parse_remaps(args.remaps))
    except ValueError as error:
        parser.error(str(error))
    asyncio.run(run(catalog))
