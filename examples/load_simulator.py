"""Repeatable WebSocket subscriber load profile; writes a JSON summary."""

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import threading
from time import monotonic

from websockets.sync.client import connect


def positive(value, maximum):
    number = int(value)
    if not 1 <= number <= maximum:
        raise argparse.ArgumentTypeError(f"must be between 1 and {maximum}")
    return number


def subscriber(url, index, seconds, start, totals, errors):
    counts = Counter()
    try:
        with connect(url, open_timeout=3, max_size=4 * 1024 * 1024) as socket:
            for topic in ("/clock", "/scan", "/odom", "/sim/diagnostics"):
                socket.send(json.dumps({"op": "subscribe", "topic": topic, "id": f"load-{index}-{topic}"}))
            start.wait(3)
            deadline = monotonic() + seconds
            while monotonic() < deadline:
                try:
                    packet = json.loads(socket.recv(timeout=min(0.25, max(0.01, deadline - monotonic()))))
                except TimeoutError:
                    continue
                if packet.get("op") == "publish":
                    counts[packet.get("topic", "")] += 1
    except Exception as error:
        errors.append(f"client {index}: {type(error).__name__}: {error}")
    totals[index] = counts


def drive(url, seconds, start):
    with connect(url, open_timeout=3, max_size=4 * 1024 * 1024) as socket:
        start.wait(3)
        deadline = monotonic() + seconds
        while monotonic() < deadline:
            socket.send(json.dumps({"op": "publish", "topic": "/cmd_vel", "msg": {
                "linear": {"x": 0.15}, "angular": {"z": 0.05},
            }}))
            threading.Event().wait(0.1)
        socket.send(json.dumps({"op": "publish", "topic": "/cmd_vel", "msg": {
            "linear": {"x": 0.0}, "angular": {"z": 0.0},
        }}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="ws://127.0.0.1:9090")
    parser.add_argument("--clients", type=lambda raw: positive(raw, 100), default=8)
    parser.add_argument("--seconds", type=lambda raw: positive(raw, 300), default=20)
    parser.add_argument("--output", type=Path, default=Path("runs/load-profile.json"))
    args = parser.parse_args()
    start = threading.Event()
    totals, errors = {}, []
    started = monotonic()
    with ThreadPoolExecutor(max_workers=args.clients + 1) as pool:
        futures = [pool.submit(subscriber, args.url, index, args.seconds, start, totals, errors)
                   for index in range(args.clients)]
        driver = pool.submit(drive, args.url, args.seconds, start)
        start.set()
        driver.result()
        for future in futures:
            future.result()
    elapsed = monotonic() - started
    topics = Counter()
    for counts in totals.values():
        topics.update(counts)
    report = {
        "format": "puppypi-load-profile-v1", "url": args.url,
        "clients": args.clients, "duration_seconds": elapsed,
        "messages_by_topic": dict(sorted(topics.items())),
        "aggregate_message_rate_hz": sum(topics.values()) / max(elapsed, 1e-9),
        "errors": errors,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    if errors:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
