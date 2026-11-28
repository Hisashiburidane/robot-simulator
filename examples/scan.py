"""Read one scan or drive straight briefly, using only the WebSocket interface."""

import argparse
import json
from time import monotonic, sleep

from websockets.sync.client import connect


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="ws://127.0.0.1:9090")
    parser.add_argument("--drive", action="store_true", help="Move the virtual robot for one second")
    args = parser.parse_args()
    with connect(args.url, open_timeout=3) as socket:
        socket.send(json.dumps({"op": "subscribe", "topic": "/scan"}))
        scan = json.loads(socket.recv(timeout=3))["msg"]
        ranges = [value for value in scan["ranges"] if value is not None]
        print(f'{scan["header"]["frame_id"]}: {len(ranges)} / {len(scan["ranges"])} valid returns')
        if ranges:
            print(f"Closest range: {min(ranges):.2f} m")
        if not args.drive:
            return
        packet = {"op": "publish", "topic": "/cmd_vel", "msg": {"linear": {"x": 0.25}}}
        until = monotonic() + 1
        try:
            while monotonic() < until:
                socket.send(json.dumps(packet))
                sleep(0.1)
        finally:
            packet["msg"]["linear"]["x"] = 0.0
            socket.send(json.dumps(packet))


if __name__ == "__main__":
    main()
