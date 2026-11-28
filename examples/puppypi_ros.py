"""Exercise the virtual PuppyPi with ordinary rosbridge JSON."""

import argparse
from base64 import b64decode
from contextlib import ExitStack
from itertools import count
import json
from pathlib import Path
from time import monotonic

from websockets.sync.client import connect


class RobotClient:
    def __init__(self, socket):
        self.socket = socket
        self.ids = count(1)

    def send(self, op, **fields):
        self.socket.send(json.dumps({"op": op, **fields}, ensure_ascii=False))

    def wait(self, matches, timeout=5):
        deadline = monotonic() + timeout
        while (remaining := deadline - monotonic()) > 0:
            packet = json.loads(self.socket.recv(timeout=remaining))
            if matches(packet):
                if packet.get("level") == "error" or packet.get("result") is False:
                    raise RuntimeError(packet.get("msg") or packet.get("values"))
                return packet
        raise TimeoutError("virtual ROS response timed out")

    def call(self, service, **args):
        identifier = f"example:{next(self.ids)}"
        self.send("call_service", service=service, id=identifier, args=args)
        return self.wait(lambda packet: packet.get("id") == identifier)["values"]

    def publish(self, topic, msg):
        self.send("publish", topic=topic, msg=msg)

    def sample(self, topic):
        self.send("subscribe", topic=topic)
        try:
            return self.wait(lambda packet: packet.get("topic") == topic)["msg"]
        finally:
            self.send("unsubscribe", topic=topic)

    def navigate(self, x, y):
        identifier = f"example:{next(self.ids)}"
        action = "/navigate_to_pose"
        self.send(
            "send_action_goal", action=action, action_type="nav2_msgs/action/NavigateToPose", id=identifier,
            args={"pose": {"header": {"frame_id": "map"}, "pose": {
                "position": {"x": x, "y": y}, "orientation": {"w": 1},
            }}},
        )
        return self.wait(lambda packet: packet.get("id") == identifier and packet["op"] != "action_feedback", timeout=120)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", action="append", help="WebSocket URL, repeat for group mode")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("graph", help="List topics, services and action servers")
    commands.add_parser("demo", help="Prepare the training ground and exercise posture, voice, camera and sensors")
    camera = commands.add_parser("camera", help="Save a frame from the virtual camera")
    camera.add_argument("output", type=Path)
    navigate = commands.add_parser("navigate", help="Send a NavigateToPose goal")
    navigate.add_argument("x", type=float)
    navigate.add_argument("y", type=float)
    group = commands.add_parser("group", help="Send one action to all simulator URLs")
    group.add_argument("action", choices=("stand", "sit", "dance", "wave"))
    options = parser.parse_args()

    with ExitStack() as stack:
        clients = [RobotClient(stack.enter_context(connect(url, open_timeout=3)))
                   for url in (options.url or ["ws://127.0.0.1:9090"])]
        robot = clients[0]
        if options.command == "graph":
            for service in ("topics", "services", "action_servers"):
                print(json.dumps(robot.call(f"/rosapi/{service}"), indent=2, ensure_ascii=False))
        elif options.command == "camera":
            frame = robot.sample("/image_raw/compressed")
            options.output.write_bytes(b64decode(frame["data"]))
        elif options.command == "navigate":
            print(robot.navigate(options.x, options.y))
        elif options.command == "group":
            for robot in clients:
                robot.send("call_service", service="/puppy_control/runActionGroup",
                           args={"name": options.action, "wait": False})
            for robot in clients:
                print(robot.wait(lambda packet: packet["op"] == "service_response"))
        else:
            robot.call("/sim/configure", layout="training")
            robot.call("/sim/accessories", led=[96, 255, 157], display="PuppyPi")
            robot.publish("/puppy_control/gait", {"mode": "march", "z_clearance": 4.0})
            robot.publish("/sim/voice", {"data": "坐下"})
            print("Camera:", robot.sample("/camera_info")["width"])
            print("Ultrasonic:", robot.sample("/ultrasonic")["range"], "m")
            print("Visible:", [item["id"] for item in robot.sample("/sim/vision")["objects"]])
            robot.call("/puppy_control/go_home")
            print("Robot returned to its standing posture")


if __name__ == "__main__":
    main()
