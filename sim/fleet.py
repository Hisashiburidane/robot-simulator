"""Shared-scene multi-PuppyPi runner with ROS namespace isolation."""

import json
import re
from typing import Mapping

from sim.engine import Planar, Simulator
from sim.protocol import Bridge
from sim.scenario import validate
from sim.world import Box, obstacles

NAMESPACE = re.compile(r"[A-Za-z][A-Za-z0-9_]{0,31}\Z")


class RobotSpawn:
    def __init__(self, namespace: str, initial_pose: Planar):
        if not isinstance(namespace, str) or not NAMESPACE.fullmatch(namespace):
            raise ValueError("robot namespace must be 1-32 letters, digits or underscores and start with a letter")
        self.namespace = namespace
        self.initial_pose = initial_pose


class FleetRuntime:
    """Several isolated ROS graphs whose robots collide in one shared 2D world."""

    def __init__(self):
        self.robots: dict[str, tuple[Simulator, Bridge]] = {}
        self._static_boxes = {}

    def reset(self, scenario: Mapping[str, object], robots: tuple[RobotSpawn, ...]) -> None:
        checked = validate(dict(scenario))
        if not 2 <= len(robots) <= 16:
            raise ValueError("fleet must contain 2 to 16 robots")
        namespaces = [robot.namespace for robot in robots]
        if len(namespaces) != len(set(namespaces)):
            raise ValueError("robot namespaces must be unique")
        self.robots.clear()
        self._static_boxes.clear()
        for spawn in robots:
            robot_scenario = {**checked, "initial_pose": {
                "x": spawn.initial_pose.x, "y": spawn.initial_pose.y, "yaw": spawn.initial_pose.yaw,
            }}
            simulator = Simulator()
            simulator.apply_scenario(robot_scenario)
            bridge = Bridge(simulator)
            self.robots[spawn.namespace] = simulator, bridge
            self._static_boxes[spawn.namespace] = obstacles(simulator.layout)

    def attach(self, namespace: str, send):
        if namespace not in self.robots:
            raise ValueError(f"unknown robot namespace: {namespace}")
        _, bridge = self.robots[namespace]

        def namespaced_sender(raw):
            packet = json.loads(raw)
            if isinstance(packet.get("topic"), str):
                packet["topic"] = self._qualify(namespace, packet["topic"])
            for key in ("service", "action"):
                if isinstance(packet.get(key), str) and packet[key].startswith("/"):
                    packet[key] = self._qualify(namespace, packet[key])
            if packet.get("op") == "publish" and isinstance(packet.get("msg"), dict):
                self._namespace_frames(packet["msg"], namespace)
            packet["node"] = f"/{namespace}{packet.get('node', '')}"
            return send(json.dumps(packet, allow_nan=False))

        return bridge.attach(namespaced_sender)

    def receive(self, namespace: str, peer, payload: str) -> None:
        if namespace not in self.robots:
            raise ValueError(f"unknown robot namespace: {namespace}")
        packet = json.loads(payload)
        for key in ("topic", "service", "action"):
            value = packet.get(key)
            prefix = f"/{namespace}/"
            if isinstance(value, str) and value.startswith(prefix):
                packet[key] = value[len(namespace) + 1:]
        if packet.get("op") == "publish" and isinstance(packet.get("msg"), dict):
            self._namespace_frames(packet["msg"], namespace)
        self.robots[namespace][1].receive(peer, json.dumps(packet, allow_nan=False))

    def detach(self, namespace: str, peer) -> None:
        self.robots[namespace][1].detach(peer)

    def advance(self) -> bool:
        if not self.robots:
            return False
        ordered = list(self.robots.items())
        for namespace, (simulator, _) in ordered:
            peers = [other.truth for other_name, (other, _) in ordered if other_name != namespace]
            simulator.boxes = self._static_boxes[namespace] + [Box(pose.x, pose.y, 1.24, 1.24) for pose in peers]
        for _, (_, bridge) in ordered:
            bridge.tick()
        return True

    def sample(self) -> Mapping[str, Mapping[str, dict]]:
        return {namespace: {topic: json.loads(packet) for topic, packet in bridge.latest.items()}
                for namespace, (_, bridge) in self.robots.items()}

    @staticmethod
    def _qualify(namespace: str, name: str) -> str:
        return f"/{namespace}{name}" if name.startswith("/") else f"/{namespace}/{name}"

    @staticmethod
    def _namespace_frames(value, namespace: str) -> None:
        if isinstance(value, dict):
            for key, item in value.items():
                if key in ("frame_id", "child_frame_id") and isinstance(item, str) and item and not item.startswith(namespace + "/"):
                    value[key] = f"{namespace}/{item}"
                else:
                    FleetRuntime._namespace_frames(item, namespace)
        elif isinstance(value, list):
            for item in value:
                FleetRuntime._namespace_frames(item, namespace)
