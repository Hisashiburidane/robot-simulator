"""Repeatable, fixed-step experiments for the virtual PuppyPi ROS graph.

Experiment files are portable JSON. Recorded messages retain the rosbridge
wire format so the same data can be inspected or replayed by external tools.
"""

from copy import deepcopy
from dataclasses import asdict, dataclass
from hashlib import sha256
import json
from math import atan2, cos, hypot, sin, sqrt
import os
from pathlib import Path
import random
import re
import subprocess
import sys
from time import perf_counter
from typing import Literal, Mapping

from sim.engine import TICK

EXPERIMENT_VERSION = 1
MAX_TICKS = 1_000_000
NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}\Z")
DEFAULT_TOPICS = (
    "/clock", "/tf", "/tf_static", "/odom", "/scan", "/imu/data",
    "/joint_states", "/sim/state", "/sim/ground_truth", "/sim/localization",
    "/map", "/plan", "/touch", "/ultrasonic",
)


@dataclass(frozen=True)
class ScheduledCommand:
    tick: int
    packet: Mapping[str, object]


@dataclass(frozen=True)
class SensorFault:
    topic: str
    kind: str
    start_tick: int
    end_tick: int | None
    settings: Mapping[str, object]


@dataclass(frozen=True)
class ExperimentSpec:
    name: str
    scenario: Mapping[str, object]
    ticks: int
    commands: tuple[ScheduledCommand, ...] = ()
    faults: tuple[SensorFault, ...] = ()
    topics: tuple[str, ...] = DEFAULT_TOPICS
    goal: Mapping[str, float] | None = None

    @classmethod
    def from_document(cls, document: Mapping[str, object]) -> "ExperimentSpec":
        if not isinstance(document, dict) or set(document) - {
            "version", "name", "scenario", "ticks", "commands", "faults", "topics", "goal",
        }:
            raise ValueError("experiment must be an object with documented v1 fields")
        if document.get("version") != EXPERIMENT_VERSION or type(document.get("version")) is not int:
            raise ValueError(f"experiment version must be {EXPERIMENT_VERSION}")
        name = document.get("name")
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise ValueError("experiment name must be 1-64 letters, digits, dots, underscores or hyphens")
        ticks = document.get("ticks")
        if type(ticks) is not int or not 1 <= ticks <= MAX_TICKS:
            raise ValueError(f"ticks must be an integer from 1 to {MAX_TICKS}")

        from sim.scenario import validate

        scenario = validate(document.get("scenario"))
        raw_commands = document.get("commands", [])
        if not isinstance(raw_commands, list):
            raise ValueError("commands must be a list")
        commands = []
        for item in raw_commands:
            if not isinstance(item, dict) or set(item) != {"tick", "packet"}:
                raise ValueError("each command must contain tick and packet")
            tick, packet = item["tick"], item["packet"]
            if type(tick) is not int or not 0 <= tick < ticks:
                raise ValueError("command tick must be inside the experiment")
            if not isinstance(packet, dict) or packet.get("op") not in {
                "publish", "call_service", "send_action_goal", "cancel_action_goal",
            }:
                raise ValueError("commands must be rosbridge publish, service or action requests")
            json.dumps(packet, allow_nan=False)
            commands.append(ScheduledCommand(tick, deepcopy(packet)))
        commands.sort(key=lambda command: command.tick)

        topics = document.get("topics", list(DEFAULT_TOPICS))
        if not isinstance(topics, list) or len(topics) > 128 or any(
            not isinstance(topic, str) or not topic.startswith("/") for topic in topics
        ):
            raise ValueError("topics must be a list of absolute ROS topic names")
        if len(set(topics)) != len(topics):
            raise ValueError("topics must be unique")

        raw_faults = document.get("faults", [])
        if not isinstance(raw_faults, list):
            raise ValueError("faults must be a list")
        faults = []
        for item in raw_faults:
            if not isinstance(item, dict) or set(item) != {"topic", "kind", "start_tick", "end_tick", "settings"}:
                raise ValueError("each fault must contain topic, kind, start_tick, end_tick and settings")
            topic, kind, start, end, settings = (
                item["topic"], item["kind"], item["start_tick"], item["end_tick"], item["settings"],
            )
            if not isinstance(topic, str) or not topic.startswith("/"):
                raise ValueError("fault topic must be an absolute topic name")
            if not isinstance(kind, str) or kind not in FaultInjector.KINDS or not isinstance(settings, dict):
                raise ValueError(f"unsupported fault kind: {kind}")
            if type(start) is not int or start < 0 or (end is not None and
                    (type(end) is not int or end <= start or end > ticks)):
                raise ValueError("fault tick range is invalid")
            FaultInjector.validate(topic, kind, settings)
            faults.append(SensorFault(topic, kind, start, end, deepcopy(settings)))

        goal = document.get("goal", scenario["initial_pose"])
        if not isinstance(goal, dict) or set(goal) != {"x", "y", "yaw"} or any(
            type(goal[key]) not in (int, float) or not abs(goal[key]) < float("inf") for key in goal
        ):
            raise ValueError("goal must contain finite x, y and yaw values")
        return cls(name, scenario, ticks, tuple(commands), tuple(faults), tuple(topics), dict(goal))

    @classmethod
    def load(cls, path: Path) -> "ExperimentSpec":
        try:
            return cls.from_document(json.loads(path.read_text(encoding="utf-8")))
        except (OSError, json.JSONDecodeError) as error:
            raise ValueError(f"cannot read experiment file {path}: {error}") from error

    def document(self) -> dict:
        return {
            "version": EXPERIMENT_VERSION, "name": self.name,
            "scenario": deepcopy(dict(self.scenario)), "ticks": self.ticks,
            "commands": [{"tick": item.tick, "packet": dict(item.packet)} for item in self.commands],
            "faults": [asdict(item) for item in self.faults], "topics": list(self.topics),
            "goal": dict(self.goal or self.scenario["initial_pose"]),
        }


@dataclass(frozen=True)
class RecordedPacket:
    tick: int
    direction: Literal["input", "output"]
    packet: Mapping[str, object]


@dataclass(frozen=True)
class ExperimentRun:
    spec: ExperimentSpec
    metadata: Mapping[str, object]
    packets: tuple[RecordedPacket, ...]


class FaultInjector:
    """Seeded sensor faults applied at the virtual graph's delivery boundary."""

    KINDS = {
        "dropout", "disconnect", "delay", "noise", "range", "resolution",
        "occlusion", "odom_error", "imu_bias", "frame_rate", "timestamp_offset", "calibration",
    }

    def __init__(self, faults, seed):
        self.faults = faults
        self.random = random.Random(seed)
        self.frames = {}
        self.delayed = []
        self.scan_delivery = {}

    @classmethod
    def validate(cls, topic, kind, settings):
        required = {
            "dropout": {"probability"}, "disconnect": set(), "delay": {"ticks"},
            "noise": {"stddev"}, "range": {"range_max"}, "resolution": {"stride"},
            "occlusion": {"angle_min", "angle_max"},
            "odom_error": {"scale", "bias_x", "bias_y"},
            "imu_bias": {"angular_z", "accel_x", "accel_y", "accel_z"},
            "frame_rate": {"period_ticks"}, "timestamp_offset": {"offset_ns"},
            "calibration": {"fx_scale", "fy_scale", "cx_offset", "cy_offset"},
        }[kind]
        if not required <= settings.keys():
            raise ValueError(f"{kind} requires settings: {', '.join(sorted(required))}")
        numeric = {key: value for key, value in settings.items() if key not in ("ticks",)}
        if any(type(value) not in (int, float) or not abs(value) < float("inf") for value in numeric.values()):
            raise ValueError("fault settings must be finite numbers")
        if kind == "dropout" and not 0 <= settings["probability"] <= 1:
            raise ValueError("dropout probability must be between 0 and 1")
        if kind == "delay" and (type(settings["ticks"]) is not int or not 1 <= settings["ticks"] <= 10000):
            raise ValueError("delay ticks must be from 1 to 10000")
        if kind == "noise" and not 0 <= settings["stddev"] <= 1:
            raise ValueError("noise standard deviation must be from 0 to 1")
        if kind == "range" and not 0.02 <= settings["range_max"] <= 100:
            raise ValueError("range_max must be from 0.02 to 100 metres")
        if kind == "resolution" and (type(settings["stride"]) is not int or not 1 <= settings["stride"] <= 180):
            raise ValueError("resolution stride must be from 1 to 180")
        if kind == "occlusion" and settings["angle_min"] >= settings["angle_max"]:
            raise ValueError("occlusion angle_min must be less than angle_max")
        if kind == "odom_error" and not 0.1 <= settings["scale"] <= 2:
            raise ValueError("odometry scale must be from 0.1 to 2")
        if kind == "frame_rate" and (type(settings["period_ticks"]) is not int or settings["period_ticks"] < 1):
            raise ValueError("frame period must be a positive number of simulation ticks")
        if kind == "timestamp_offset" and type(settings["offset_ns"]) is not int:
            raise ValueError("offset_ns must be an integer")
        if kind == "calibration" and (settings["fx_scale"] <= 0 or settings["fy_scale"] <= 0):
            raise ValueError("focal scale must be positive")
        supported = {
            "noise": {"/scan"}, "range": {"/scan"}, "resolution": {"/scan"},
            "occlusion": {"/scan"}, "odom_error": {"/odom"}, "imu_bias": {"/imu/data"},
            "calibration": {"/camera_info"},
        }
        if kind in supported and topic not in supported[kind]:
            raise ValueError(f"{kind} fault is not supported for {topic}")

    def active(self, fault, tick):
        return tick >= fault.start_tick and (fault.end_tick is None or tick < fault.end_tick)

    def emit(self, tick, topic, message):
        """Return a transformed packet or None; delayed output is queued."""
        current = deepcopy(message)
        for fault in self.faults:
            tf_odometry = topic == "/tf" and fault.topic == "/odom" and fault.kind == "odom_error"
            if (fault.topic != topic and not tf_odometry) or not self.active(fault, tick):
                continue
            settings = fault.settings
            if topic == "/scan" and fault.kind in ("noise", "range", "resolution", "occlusion"):
                continue  # Applied before internal mapping consumes the scan.
            if topic == "/scan" and fault.kind in ("dropout", "disconnect"):
                if tick in self.scan_delivery:
                    if self.scan_delivery[tick] is False:
                        return None
                    continue
                if fault.kind == "disconnect" or self.random.random() < settings.get("probability", 0):
                    return None
                continue
            if fault.kind == "disconnect":
                return None
            if fault.kind == "dropout" and self.random.random() < settings["probability"]:
                return None
            if fault.kind == "delay":
                self.delayed.append((tick + settings["ticks"], topic, current))
                return None
            if fault.kind == "frame_rate":
                count = self.frames.get(topic, 0)
                self.frames[topic] = count + 1
                if tick % settings["period_ticks"]:
                    return None
            if fault.kind == "timestamp_offset":
                self._shift_stamps(current, settings["offset_ns"])
            elif fault.kind == "noise" and topic == "/scan":
                current["ranges"] = [None if value is None else max(current["range_min"],
                    min(current["range_max"], value + self.random.gauss(0, settings["stddev"])))
                    for value in current["ranges"]]
            elif fault.kind == "range" and topic == "/scan":
                current["range_max"] = max(current["range_min"], settings["range_max"])
                current["ranges"] = [None if value is None else min(value, current["range_max"])
                                      for value in current["ranges"]]
            elif fault.kind == "resolution" and topic == "/scan":
                stride = settings["stride"]
                current["ranges"] = current["ranges"][::stride]
                current["angle_increment"] *= stride
                current["angle_max"] = current["angle_min"] + (len(current["ranges"]) - 1) * current["angle_increment"]
            elif fault.kind == "occlusion" and topic == "/scan":
                current["ranges"] = [None if settings["angle_min"] <= current["angle_min"] + index * current["angle_increment"] <= settings["angle_max"] else value
                                      for index, value in enumerate(current["ranges"])]
            elif fault.kind == "odom_error" and topic == "/odom":
                pose = current["pose"]["pose"]["position"]
                twist = current["twist"]["twist"]["linear"]
                pose["x"] = pose.get("x", 0) * settings["scale"] + settings["bias_x"]
                pose["y"] = pose.get("y", 0) * settings["scale"] + settings["bias_y"]
                twist["x"] = twist.get("x", 0) * settings["scale"]
                twist["y"] = twist.get("y", 0) * settings["scale"]
            elif fault.kind == "odom_error" and topic == "/tf":
                for transform in current.get("transforms", []):
                    if transform.get("child_frame_id") == "base_link" and transform.get("header", {}).get("frame_id") == "odom":
                        position = transform["transform"]["translation"]
                        position["x"] = position.get("x", 0) * settings["scale"] + settings["bias_x"]
                        position["y"] = position.get("y", 0) * settings["scale"] + settings["bias_y"]
            elif fault.kind == "imu_bias" and topic == "/imu/data":
                current["angular_velocity"]["z"] += settings["angular_z"]
                for axis in "xyz":
                    current["linear_acceleration"][axis] += settings[f"accel_{axis}"]
            elif fault.kind == "calibration" and topic == "/camera_info":
                current["k"][0] *= settings["fx_scale"]
                current["k"][4] *= settings["fy_scale"]
                current["k"][2] += settings["cx_offset"]
                current["k"][5] += settings["cy_offset"]
                current["p"][0] *= settings["fx_scale"]
                current["p"][5] *= settings["fy_scale"]
                current["p"][2] += settings["cx_offset"]
                current["p"][6] += settings["cy_offset"]
        return current

    @staticmethod
    def _shift_stamps(message, offset):
        headers = []
        if isinstance(message.get("header"), dict):
            headers.append(message["header"])
        headers.extend(item.get("header", {}) for item in message.get("transforms", [])
                       if isinstance(item, dict))
        for header in headers:
            stamp = header.get("stamp", {})
            total = stamp.get("sec", 0) * 1_000_000_000 + stamp.get("nanosec", 0) + offset
            stamp["sec"], stamp["nanosec"] = divmod(total, 1_000_000_000)

    def sample_scan(self, tick, message):
        """Corrupt the scan before internal mapping and ROS publication consume it."""
        current = deepcopy(message)
        drop = False
        for fault in self.faults:
            if fault.topic != "/scan" or not self.active(fault, tick):
                continue
            settings = fault.settings
            if fault.kind == "disconnect":
                drop = True
            elif fault.kind == "dropout" and self.random.random() < settings["probability"]:
                drop = True
            elif fault.kind == "noise":
                current["ranges"] = [None if value is None else max(current["range_min"],
                    min(current["range_max"], value + self.random.gauss(0, settings["stddev"])))
                    for value in current["ranges"]]
            elif fault.kind == "range":
                old_max = current["range_max"]
                current["range_max"] = max(current["range_min"], settings["range_max"])
                current["ranges"] = [None if value is None else current["range_max"] if value >= old_max else min(value, current["range_max"])
                                      for value in current["ranges"]]
            elif fault.kind == "resolution":
                stride = settings["stride"]
                current["ranges"] = current["ranges"][::stride]
                current["angle_increment"] *= stride
                current["angle_max"] = current["angle_min"] + (len(current["ranges"]) - 1) * current["angle_increment"]
            elif fault.kind == "occlusion":
                current["ranges"] = [None if settings["angle_min"] <= current["angle_min"] + index * current["angle_increment"] <= settings["angle_max"] else value
                                      for index, value in enumerate(current["ranges"])]
        self.scan_delivery[tick] = not drop
        if drop:
            current["ranges"] = [None] * len(current["ranges"])
        return current

    def flush(self, tick, emit):
        pending, self.delayed = self.delayed, []
        for due, topic, message in pending:
            if due <= tick:
                emit(topic, message)
            else:
                self.delayed.append((due, topic, message))


class ExperimentRunner:
    def run(self, spec: ExperimentSpec) -> ExperimentRun:
        from sim.engine import Simulator
        from sim.protocol import Bridge, message

        simulator = Simulator()
        wall_start = perf_counter()
        simulator.apply_scenario(spec.scenario)
        bridge = Bridge(simulator)
        bridge.puppy.load_scenario_fixtures(spec.scenario["fixtures"])
        current_tick = 0
        packets = []
        faults = FaultInjector(spec.faults, spec.scenario["seed"])
        original_scan = simulator.scan

        def faulted_scan(stamp):
            return faults.sample_scan(current_tick, original_scan(stamp))

        simulator.scan = faulted_scan
        observer = bridge.attach(lambda raw: packets.append(RecordedPacket(
            current_tick, "output", json.loads(raw),
        )))
        controller = bridge.attach(lambda raw: packets.append(RecordedPacket(
            current_tick, "output", json.loads(raw),
        )))
        for topic in spec.topics:
            bridge.receive(observer, message("subscribe", topic=topic))

        original_emit = bridge.emit

        def fault_emit(topic, payload):
            altered = faults.emit(current_tick, topic, payload)
            if altered is not None:
                original_emit(topic, altered)

        bridge.emit = fault_emit
        bridge.emit("/tf_static", bridge.static_transforms(0))
        by_tick = {}
        for command in spec.commands:
            by_tick.setdefault(command.tick, []).append(command)
        for current_tick in range(spec.ticks):
            for command in by_tick.get(current_tick, ()):
                packet = dict(command.packet)
                packets.append(RecordedPacket(current_tick, "input", packet))
                bridge.receive(controller, json.dumps(packet, allow_nan=False))
            bridge.tick()
            faults.flush(current_tick, original_emit)

        return ExperimentRun(spec, {
            "format": "puppypi-experiment-recording-v1",
            "backend": "python", "revision": source_revision(),
            "python": sys.version.split()[0], "seed": spec.scenario["seed"],
            "ticks": spec.ticks, "step_seconds": TICK,
            "wall_seconds": perf_counter() - wall_start,
        }, tuple(packets))

    def replay(self, recording: ExperimentRun) -> ExperimentRun:
        replayed = self.run(recording.spec)
        expected = [(item.tick, item.direction, item.packet) for item in recording.packets]
        actual = [(item.tick, item.direction, item.packet) for item in replayed.packets]
        if actual != expected:
            first = next((index for index, pair in enumerate(zip(expected, actual)) if pair[0] != pair[1]),
                         min(len(expected), len(actual)))
            raise ValueError(f"replay diverged at packet {first}: expected {len(expected)} packets, got {len(actual)}")
        return replayed


class ExperimentRecording:
    @staticmethod
    def write(path: Path, run: ExperimentRun) -> None:
        document = {
            "format": "puppypi-experiment-recording-v1",
            "metadata": dict(run.metadata), "spec": run.spec.document(),
            "packets": [asdict(packet) for packet in run.packets],
        }
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(document, ensure_ascii=False, allow_nan=False, indent=2) + "\n", encoding="utf-8")

    @staticmethod
    def read(path: Path) -> ExperimentRun:
        document = json.loads(path.read_text(encoding="utf-8"))
        if document.get("format") != "puppypi-experiment-recording-v1":
            raise ValueError("unsupported experiment recording format")
        spec = ExperimentSpec.from_document(document["spec"])
        packets = tuple(RecordedPacket(item["tick"], item["direction"], item["packet"])
                        for item in document["packets"])
        return ExperimentRun(spec, document["metadata"], packets)


@dataclass(frozen=True)
class MetricResult:
    name: str
    value: float
    unit: str


class ExperimentMetrics:
    @staticmethod
    def measure(run: ExperimentRun) -> tuple[MetricResult, ...]:
        outputs = [item.packet for item in run.packets if item.direction == "output"]
        truth = [item["msg"]["pose"]["pose"]["position"] for item in outputs
                 if item.get("topic") == "/sim/ground_truth"]
        odom = [item["msg"]["pose"]["pose"]["position"] for item in outputs
                if item.get("topic") == "/odom"]
        target = run.spec.goal or run.spec.scenario["initial_pose"]
        endpoint = hypot(truth[-1]["x"] - target["x"], truth[-1]["y"] - target["y"]) if truth else 0.0
        error = ExperimentMetrics._aligned_rmse(truth, odom)
        collisions = sum(1 for item in outputs if item.get("topic") == "/sim/state" and item["msg"].get("collision"))
        navigation_results = []
        for item in outputs:
            if item.get("op") == "action_result" and item.get("action") in ("/navigate_to_pose", "/navigate_through_poses"):
                navigation_results.append(item.get("status") == 4)
        runtime = run.spec.ticks * TICK
        real_factor = runtime / max(1e-9, run.metadata.get("wall_seconds", runtime))
        map_tf = [transform for item in outputs if item.get("topic") == "/tf"
                  for transform in item["msg"].get("transforms", [])
                  if transform.get("header", {}).get("frame_id") == "map"
                  and transform.get("child_frame_id") == "odom"]
        correction = 0.0
        if len(map_tf) > 1:
            first = map_tf[0]["transform"]
            last = map_tf[-1]["transform"]
            correction = hypot(last["translation"]["x"] - first["translation"]["x"],
                               last["translation"]["y"] - first["translation"]["y"])
        first_command = next((item for item in run.packets if item.direction == "input"
                              and item.packet.get("op") == "publish"
                              and item.packet.get("topic") in ("/cmd_vel", "/cmd_vel_nav")), None)
        active_state = next((item for item in run.packets if item.direction == "output"
                             and item.packet.get("topic") == "/sim/state"
                             and item.packet.get("msg", {}).get("active")), None)
        command_latency = max(0, active_state.tick - first_command.tick) * TICK if first_command and active_state else 0.0
        latest_maps = {}
        map_to_odom = None
        for item in outputs:
            if item.get("topic") in ("/map", "/sim/map"):
                latest_maps[item["topic"]] = item["msg"]
            elif item.get("topic") == "/tf":
                for transform in item["msg"].get("transforms", []):
                    if (transform.get("header", {}).get("frame_id"), transform.get("child_frame_id")) == ("map", "odom"):
                        map_to_odom = transform["transform"]
        map_iou = 0.0
        if "/map" in latest_maps and "/sim/map" in latest_maps:
            truth_cells = ExperimentMetrics._occupied_in_odom(latest_maps["/sim/map"])
            estimated_cells = ExperimentMetrics._occupied_in_odom(latest_maps["/map"], map_to_odom)
            union = truth_cells | estimated_cells
            map_iou = len(truth_cells & estimated_cells) / len(union) if union else 1.0
        return (
            MetricResult("final_position_error", endpoint, "m"),
            MetricResult("aligned_odom_trajectory_rmse", error, "m"),
            MetricResult("map_to_odom_correction_delta", correction, "m"),
            MetricResult("collision_samples", float(collisions), "count"),
            MetricResult("navigation_goals_success_rate", sum(navigation_results) / len(navigation_results) if navigation_results else 0.0, "ratio"),
            MetricResult("reference_map_occupied_iou", map_iou, "ratio"),
            MetricResult("command_to_active_latency", command_latency, "s"),
            MetricResult("simulated_duration", runtime, "s"),
            MetricResult("real_time_factor", real_factor, "ratio"),
        )

    @staticmethod
    def _aligned_rmse(reference, estimate):
        count = min(len(reference), len(estimate))
        if not count:
            return 0.0
        a, b = reference[:count], estimate[:count]
        acx, acy = sum(p["x"] for p in a) / count, sum(p["y"] for p in a) / count
        bcx, bcy = sum(p["x"] for p in b) / count, sum(p["y"] for p in b) / count
        dot = cross = 0.0
        for left, right in zip(a, b):
            ax, ay, bx, by = left["x"] - acx, left["y"] - acy, right["x"] - bcx, right["y"] - bcy
            dot += ax * bx + ay * by
            cross += ax * by - ay * bx
        angle = atan2(cross, dot)
        c, s = cos(angle), sin(angle)
        return sqrt(sum(((p["x"] - acx) - ((q["x"] - bcx) * c - (q["y"] - bcy) * s)) ** 2 +
                        ((p["y"] - acy) - ((q["x"] - bcx) * s + (q["y"] - bcy) * c)) ** 2
                        for p, q in zip(a, b)) / count)

    @staticmethod
    def _occupied_in_odom(grid, map_to_odom=None):
        info = grid.get("info", {})
        width, height = info.get("width", 0), info.get("height", 0)
        resolution = info.get("resolution", 0)
        data = grid.get("data", [])
        origin = info.get("origin", {}).get("position", {})
        rotation = info.get("origin", {}).get("orientation", {})
        if type(width) is not int or type(height) is not int or resolution <= 0 or len(data) != width * height:
            return set()
        origin_yaw = atan2(2 * (rotation.get("w", 1) * rotation.get("z", 0) + rotation.get("x", 0) * rotation.get("y", 0)),
                           1 - 2 * (rotation.get("y", 0) ** 2 + rotation.get("z", 0) ** 2))
        c0, s0 = cos(origin_yaw), sin(origin_yaw)
        tf_translation = (0.0, 0.0)
        tf_yaw = 0.0
        if map_to_odom:
            tf_translation = (map_to_odom.get("translation", {}).get("x", 0),
                              map_to_odom.get("translation", {}).get("y", 0))
            q = map_to_odom.get("rotation", {})
            tf_yaw = atan2(2 * q.get("w", 1) * q.get("z", 0), 1 - 2 * q.get("z", 0) ** 2)
        c1, s1 = cos(tf_yaw), sin(tf_yaw)
        result = set()
        for index, value in enumerate(data):
            if type(value) not in (int, float) or value < 65:
                continue
            local_x = (index % width + 0.5) * resolution
            local_y = (index // width + 0.5) * resolution
            map_x = origin.get("x", 0) + local_x * c0 - local_y * s0
            map_y = origin.get("y", 0) + local_x * s0 + local_y * c0
            offset_x, offset_y = map_x - tf_translation[0], map_y - tf_translation[1]
            odom_x, odom_y = offset_x * c1 + offset_y * s1, -offset_x * s1 + offset_y * c1
            result.add((round(odom_x / resolution), round(odom_y / resolution)))
        return result


@dataclass(frozen=True)
class CourseExperiment:
    name: str
    title: str
    spec: ExperimentSpec
    input_mode: Literal["synthetic", "built_in", "external"]
    expected_topics: tuple[str, ...]
    success_criteria: tuple[str, ...]
    limitations: str


def source_revision() -> str:
    override = os.environ.get("PUPPYPI_REVISION")
    if override:
        return override
    try:
        commit = subprocess.check_output(["git", "rev-parse", "HEAD"], stderr=subprocess.DEVNULL, text=True).strip()
    except (OSError, subprocess.CalledProcessError):
        commit = "unversioned"
    digest = sha256()
    root = Path(__file__).resolve().parents[1]
    patterns = (
        "sim/**/*.py", "tests/**/*.py", "examples/**/*.py", "examples/**/*.yaml", "examples/**/*.rviz",
        "scripts/**/*.sh", "scripts/**/*.py", "models/**/*.urdf", "*.toml", "Dockerfile*",
        "compose.yaml", "validation/**/*.json",
    )
    files = {path for pattern in patterns for path in root.glob(pattern) if path.is_file()}
    for path in sorted(files):
        digest.update(path.relative_to(root).as_posix().encode())
        digest.update(path.read_bytes())
    return f"{commit}+tree-sha256:{digest.hexdigest()}"


def course_catalog() -> tuple[CourseExperiment, ...]:
    from sim.perception import fixtures

    courses = (
        ("color-detect", "颜色识别", "synthetic", "color_detect", ("/sim/vision",), "检测到目标颜色", "合成几何图像与颜色标签；训练颜色阈值逻辑，不等价于相机成像"),
        ("tag-track", "AprilTag 跟踪", "synthetic", "tag_track", ("/sim/vision",), "输出 tag36h11 标签位姿", "标签位置由场景几何生成；不运行真实 AprilTag 检测器"),
        ("line-follow", "巡线", "built_in", "line_follow", ("/sim/vision", "/odom"), "机器人沿训练场路线移动", "内置控制器演示传感器闭环；外接控制器可订阅 /sim/vision"),
        ("stairs", "台阶动作", "built_in", "stairs", ("/joint_states", "/sim/puppy"), "产生 climb_stairs 姿态关键帧", "台阶与四足接触未使用动力学仿真"),
        ("ball-kick", "球类互动", "built_in", "ball_track", ("/sim/vision", "/sim/puppy"), "看到球后触发踢球动作", "球体移动和动作均为脚本化运动"),
        ("touch", "触摸传感器", "synthetic", "idle", ("/touch",), "按场景输入读到触摸状态", "使用显式触摸注入；未模拟实体开关电路"),
        ("ultrasonic", "超声波避障", "built_in", "ultrasonic_avoid", ("/ultrasonic", "/odom"), "靠近障碍时转向避让", "量程按场景几何计算，不含声学传播"),
        ("lidar-follow", "雷达跟随", "built_in", "lidar_follow", ("/scan", "/odom"), "跟随前方可测目标并保持距离", "使用简化距离控制器"),
        ("grasp", "机械臂抓放", "built_in", "color_grab", ("/sim/puppy", "/joint_states"), "抓取工作空间中的目标块", "夹持使用几何判定而非接触求解"),
        ("external-vision", "外接视觉算法", "external", "idle", ("/image_raw", "/camera_info", "/sim/vision"), "外部 ROS 节点处理图像并通过其 ROS 接口返回结果", "仿真相机输出合成图像；算法本身须由用户提供"),
    )
    results = []
    for name, title, mode, skill, topics, criteria, limitation in courses:
        layout = "training" if name not in ("touch", "ultrasonic", "lidar-follow") else "warehouse"
        spec = ExperimentSpec.from_document({
            "version": 1, "name": f"course-{name}", "scenario": {
                "version": 1, "layout": layout, "seed": 51,
                "initial_pose": {"x": -2.4 if layout == "training" else -4.5, "y": -2.4 if layout == "training" else 0.0, "yaw": 0.0},
                "sensor": {"noise": 0, "dropout": 0, "drift": 0},
                "fixtures": [vars(item) for item in fixtures(layout).values()],
            }, "ticks": 300, "commands": [{"tick": 0, "packet": {
                "op": "call_service", "service": "/sim/skills", "args": {"mode": skill},
            }}], "topics": list(set(DEFAULT_TOPICS + topics)),
        })
        results.append(CourseExperiment(name, title, spec, mode, topics, (criteria,), limitation))
    return tuple(results)


def main(argv=None):
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("experiment", type=Path, nargs="?")
    parser.add_argument("--output", type=Path, default=Path("runs"))
    parser.add_argument("--verify-replay", type=Path, help="rerun this recording's input and compare every output")
    args = parser.parse_args(argv)
    runner = ExperimentRunner()
    if args.verify_replay:
        recorded = ExperimentRecording.read(args.verify_replay)
        run = runner.replay(recorded)
        spec = recorded.spec
    else:
        if args.experiment is None:
            parser.error("provide an experiment file or --verify-replay recording")
        spec = ExperimentSpec.load(args.experiment)
        run = runner.run(spec)
    destination = args.output / f"{spec.name}.json" if not args.verify_replay else args.verify_replay
    ExperimentRecording.write(destination, run)
    print(json.dumps({"recording": str(destination), "packets": len(run.packets),
                      "metrics": [asdict(item) for item in ExperimentMetrics.measure(run)]}, indent=2))


if __name__ == "__main__":
    main()
