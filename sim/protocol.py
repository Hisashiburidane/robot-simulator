"""A local ROS graph over rosbridge JSON, backed by the PuppyPi simulator."""

from dataclasses import asdict, dataclass, field
from itertools import count
import json
from math import atan2, cos, sin
import re
from time import monotonic

from sim.engine import TICK, header, transform, vector
from sim.mapping import MappingSession, ScanMapper, export_grid, import_grid
from sim.mech import MECH_SERVICES, MECH_STATE, MECH_TELEMETRY, telemetry_samples
from sim.perception import Fixture
from sim.puppy import COURSE_ACTIONS, COURSE_SERVICES, COURSE_TOPICS, COURSE_WRITES
from sim.runtime import SAMPLE_TICKS, SimulationRuntime
from sim.scenario import validate as validate_scenario

TWIST = "geometry_msgs/msg/Twist"
GRID = "nav_msgs/msg/OccupancyGrid"
TOPICS = {
    "/cmd_vel": TWIST, "/cmd_vel_nav": TWIST,
    "/scan": "sensor_msgs/msg/LaserScan", "/odom": "nav_msgs/msg/Odometry", "/imu/data": "sensor_msgs/msg/Imu",
    "/tf": "tf2_msgs/msg/TFMessage", "/tf_static": "tf2_msgs/msg/TFMessage",
    "/clock": "rosgraph_msgs/msg/Clock",
    "/sim/state": "puppypi_lab/StateV1", "/sim/diagnostics": "puppypi_lab/DiagnosticsV1",
    "/sim/map": GRID, "/map": GRID, "/sim/localization": "geometry_msgs/msg/PoseStamped",
    **COURSE_TOPICS,
}
VELOCITY = {"/cmd_vel", "/cmd_vel_nav"}
EXTERNAL = {"/map", "/sim/localization"}
SKILL_CONTROLS = {
    "/lidar_app/set_running", "/color_tracking/enable_color_tracking",
    "/color_tracking/stop", "/sim/skills",
}
LATCHED = {"/tf_static", "/sim/state", "/sim/map", "/sim/puppy", "/map", "/sim/localization", "/plan", "/camera_info", "/sim/speech",
           "/sim/actions/state", "/sim/speech/heard", "/sim/vision/external_result", "/sim/gesture/recognized",
           MECH_STATE, *MECH_TELEMETRY}
SPEECH_INPUTS = {"/tts_node/tts_text", "/agent_process/result", "/sim/speech/say", "/sim/voice", "/sim/speech/asr_result"}
DISCOVERY = (
    "topics", "topic_type", "nodes", "services", "service_type", "action_servers", "action_type",
    "publishers", "subscribers", "get_param", "set_param", "has_param", "delete_param", "get_param_names",
)
SERVICES = {
    **{f"/rosapi/{name}": f"rosapi_msgs/srv/{''.join(word.capitalize() for word in name.split('_'))}" for name in DISCOVERY},
    "/sim/reset": "std_srvs/srv/Trigger", "/sim/configure": "puppypi_lab/srv/Configure", **COURSE_SERVICES,
    "/sim/pause": "std_srvs/srv/Trigger", "/sim/resume": "std_srvs/srv/Trigger",
    "/sim/step": "std_srvs/srv/Trigger", "/sim/set_rate": "puppypi_lab/srv/SetRate",
    "/sim/scenario": "puppypi_lab/srv/Scenario", "/sim/entities": "puppypi_lab/srv/GetEntities",
    "/sim/map_io": "puppypi_lab/srv/MapIo", "/sim/mapping_source": "puppypi_lab/srv/SetMappingSource",
}
GRAPH_NAME = re.compile(r"/[A-Za-z_][\w]*(?:/[A-Za-z_][\w]*)*", re.ASCII)
TYPE_NAME = re.compile(r"[A-Za-z_][\w]*/(?:(msg|srv|action)/)?[A-Za-z_][\w]*", re.ASCII)
REQUEST_TIMEOUT = 8.0


def name(value, label):
    if not isinstance(value, str) or not GRAPH_NAME.fullmatch(value) or len(value) > 180:
        raise ValueError(f"invalid ROS {label} name")
    return value


def typename(value, kind):
    match = TYPE_NAME.fullmatch(value) if isinstance(value, str) else None
    if not match or match[1] not in (None, kind):
        raise ValueError(f"expected a ROS {kind} type")
    if match[1] is None:
        package, basename = value.split("/")
        return f"{package}/{kind}/{basename}"
    return value


@dataclass
class Subscription:
    throttle: float
    last_sent: float = float("-inf")


@dataclass(eq=False)
class Peer:
    send: object
    node: str
    subscriptions: dict = field(default_factory=dict)
    advertised: set = field(default_factory=set)
    pending_samples: set[str] = field(default_factory=set)


@dataclass
class ServiceCall:
    client: Peer
    provider: Peer
    service: str
    client_id: str | None
    deadline: float


@dataclass
class Goal:
    client: Peer
    identifier: str
    action: str
    feedback: bool
    provider: Peer | None = None
    group: str | None = None
    serial: int | None = None
    deadline: float | None = None


def message(op, **fields):
    return json.dumps({"op": op, **fields}, allow_nan=False, separators=(",", ":"))


def reject_constant(value):
    raise ValueError(f"{value} is invalid JSON")


def object_or_empty(value, description):
    if not isinstance(value, dict):
        raise ValueError(f"{description} must be an object")
    return value


class Bridge:
    def __init__(self, simulator):
        self.simulator = simulator
        self.runtime = SimulationRuntime(simulator)
        self.puppy = self.runtime.puppy
        self.peers = set()
        self.latest = {}
        self.topics = TOPICS.copy()
        self.services = {}
        self.actions = {}
        self.params = {"/puppy_control/robot_name": '"puppypi"'}
        self.calls = {}
        self.action_calls = {}
        self.goals = {}
        self.waiting = None
        self.external_map = None
        self.external_localization = None
        self.mapping_session = MappingSession(simulator)
        self.sequence = count(1)

    def attach(self, send):
        peer = Peer(send, f"/client_{next(self.sequence)}")
        self.peers.add(peer)
        return peer

    def detach(self, peer):
        self.peers.discard(peer)
        self.simulator.stop(peer)
        if self.external_map is peer:
            self.external_map = None
            self.external_localization = None
            self.puppy.mapper = ScanMapper(self.simulator, known_map=self.puppy.known_map)
            self.clear_map()
        for call_id, call in list(self.calls.items()):
            if call.provider is peer or call.client is peer:
                self.calls.pop(call_id)
                if call.provider is peer and call.client is not peer:
                    self.reply(call.client, call.service, call.client_id, False, {"message": "service provider disconnected"})
        for key, (provider, _) in list(self.services.items()):
            if provider is peer:
                self.services.pop(key)
        for key, (provider, _) in list(self.actions.items()):
            if provider is peer:
                self.actions.pop(key)
        for goal in list(self.goals.values()):
            if goal.client is peer:
                self.cancel_goal(goal)
        for secret, goal in list(self.action_calls.items()):
            if goal.provider is peer or goal.client is peer:
                self.action_calls.pop(secret)
                if goal.provider is peer and goal.client is not peer:
                    self.action_result(goal, 6, {"message": "action provider disconnected"})
                elif goal.provider is not peer:
                    goal.provider.send(message("cancel_action_goal", id=secret, action=goal.action))
        if self.waiting and self.waiting[0] is peer:
            self.waiting = None
        self.prune_topics()

    def prune_topics(self):
        for topic in self.topics.keys() - TOPICS.keys():
            if not any(topic in (peer.advertised | peer.subscriptions.keys()) for peer in self.peers):
                self.topics.pop(topic)

    def emit(self, topic, msg, *, keep_latest=False):
        payload = None
        if topic in LATCHED:
            payload = self.latest[topic] = message("publish", topic=topic, msg=msg)
        now = monotonic()
        for peer in self.peers:
            subscriptions = peer.subscriptions.get(topic, {})
            due = [sub for sub in subscriptions.values() if now - sub.last_sent >= sub.throttle]
            if due:
                payload = payload or message("publish", topic=topic, msg=msg)
                self.send_sample(peer, topic, payload, due, now)
            elif keep_latest and subscriptions and topic in LATCHED:
                peer.pending_samples.add(topic)

    @staticmethod
    def send_sample(peer, topic, payload, due, now):
        peer.send(payload)
        peer.pending_samples.discard(topic)
        for sub in due:
            sub.last_sent = now

    def flush_pending_samples(self, now):
        # A control can change a latched state when the simulation clock is stopped.
        for peer in self.peers:
            for topic in tuple(peer.pending_samples):
                payload = self.latest.get(topic)
                if payload is None:
                    peer.pending_samples.discard(topic)
                    continue
                due = [sub for sub in peer.subscriptions.get(topic, {}).values() if now - sub.last_sent >= sub.throttle]
                if due:
                    self.send_sample(peer, topic, payload, due, now)

    def receive(self, peer, payload):
        packet = {}
        try:
            if not isinstance(payload, str):
                raise ValueError("expected a JSON text frame")
            packet = object_or_empty(json.loads(payload, parse_constant=reject_constant), "frame")
            self.dispatch(peer, packet)
        except (ValueError, OverflowError, RecursionError) as error:
            fields = {"id": packet["id"]} if isinstance(packet.get("id"), str) else {}
            peer.send(message("status", level="error", msg=str(error), **fields))

    def dispatch(self, peer, packet):
        operation = packet.get("op")
        identifier = packet.get("id")
        if identifier is not None and (not isinstance(identifier, str) or len(identifier) > 200):
            raise ValueError("id must be a string up to 200 characters")
        if operation == "call_service":
            self.call(peer, packet)
        elif operation in ("advertise_service", "unadvertise_service"):
            self.advertisement(self.services, SERVICES, "service", "srv", peer, packet)
        elif operation == "service_response":
            self.relay_service(peer, packet)
        elif operation in ("advertise_action", "unadvertise_action"):
            self.advertisement(self.actions, COURSE_ACTIONS, "action", "action", peer, packet)
        elif operation in ("send_action_goal", "cancel_action_goal", "action_feedback", "action_result"):
            self.action(peer, packet)
        else:
            self.topic(peer, packet)

    def topic(self, peer, packet):
        operation, identifier = packet.get("op"), packet.get("id")
        topic = packet.get("topic")
        if not isinstance(topic, str):
            raise ValueError("unknown topic")
        if operation == "unsubscribe":
            if identifier is None:
                peer.subscriptions.pop(topic, None)
            elif topic in peer.subscriptions:
                peer.subscriptions[topic].pop(identifier, None)
                if not peer.subscriptions[topic]:
                    peer.subscriptions.pop(topic)
            if topic not in peer.subscriptions:
                peer.pending_samples.discard(topic)
            self.prune_topics()
            return
        if operation == "unadvertise":
            peer.advertised.discard(topic)
            self.prune_topics()
            return

        declared = packet.get("type")
        if topic not in self.topics and operation in ("subscribe", "advertise", "publish") and declared is not None:
            self.topics[name(topic, "topic")] = typename(declared, "msg")
        canonical = self.topics.get(topic)
        if canonical is None:
            raise ValueError("unknown topic; advertise it with a message type first")
        if declared is not None and declared not in (canonical, canonical.replace("/msg/", "/")):
            raise ValueError(f"{topic} uses {canonical}")

        if operation == "subscribe":
            if packet.get("compression", "none") != "none":
                raise ValueError("only uncompressed JSON is supported")
            interval = packet.get("throttle_rate", 0)
            if type(interval) is not int or not 0 <= interval <= 60_000:
                raise ValueError("throttle_rate must be an integer from 0 to 60000 ms")
            subscription = Subscription(interval / 1000)
            peer.subscriptions.setdefault(topic, {})[identifier] = subscription
            if topic in self.latest:
                self.send_sample(peer, topic, self.latest[topic], (subscription,), monotonic())
            return
        if operation not in ("advertise", "publish"):
            raise ValueError("unsupported operation")
        if topic in TOPICS and topic not in VELOCITY | EXTERNAL | COURSE_WRITES:
            raise ValueError(f"{topic} is read only")
        if operation == "advertise":
            peer.advertised.add(topic)
            return
        msg = object_or_empty(packet.get("msg"), "msg")
        # Validate JSON numbers before changing robot state.
        json.dumps(msg, allow_nan=False)
        peer.advertised.add(topic)
        synthesis_request = None
        if topic in VELOCITY:
            msg = self.simulator.drive(msg, peer)
            self.take_control("manual")
        elif topic in COURSE_WRITES:
            if topic == "/goal_pose":
                self.take_control("navigation")
            elif topic == "/puppy_control/velocity":
                self.take_control("manual")
            elif topic == "/sim/actions/run":
                self.puppy.action_definition(msg.get("data"))
                self.take_control("pose")
            synthesis_request = self.puppy.publish(topic, msg, peer)
        elif topic in EXTERNAL:
            self.external_map = peer
            if topic == "/sim/localization":
                self.external_localization = msg
        self.emit(topic, msg)
        if topic in SPEECH_INPUTS:
            self.emit("/sim/speech", {"data": self.puppy.speech})
            if topic in ("/sim/voice", "/sim/speech/asr_result"):
                self.emit("/sim/speech/heard", {"data": self.puppy.heard})
            if synthesis_request is not None:
                self.emit("/sim/speech/tts_request", {"data": synthesis_request})
        elif topic == "/sim/actions/run":
            self.emit("/sim/actions/state", {"data": self.puppy.action_status})
        elif topic == "/sim/gesture":
            self.emit("/sim/gesture/recognized", {"data": self.puppy.recognized_gesture})
        elif topic == "/sim/vision/model_result":
            self.emit("/sim/vision/external_result", {"data": self.puppy.external_detection_report})

    def advertisement(self, table, builtins, key, kind, peer, packet):
        label = name(packet.get(key), key)
        if packet["op"].startswith("unadvertise"):
            if label not in table or table[label][0] is not peer:
                raise ValueError(f"this client does not advertise {label}")
            table.pop(label)
            return
        if label in builtins or label in table and table[label][0] is not peer:
            raise ValueError(f"{label} already has a provider")
        table[label] = (peer, typename(packet.get("type"), kind))

    @staticmethod
    def reply(peer, service, identifier, ok, values):
        fields = {"id": identifier} if identifier is not None else {}
        peer.send(message("service_response", service=service, values=values, result=ok, **fields))

    def call(self, peer, packet):
        service, identifier = name(packet.get("service"), "service"), packet.get("id")
        args = object_or_empty(packet.get("args", {}), "service args")
        if service in self.services:
            if len(self.calls) >= 128:
                self.reply(peer, service, identifier, False, {"message": "too many pending service calls"})
                return
            provider, _ = self.services[service]
            token = f"request:{next(self.sequence)}"
            self.calls[token] = ServiceCall(peer, provider, service, identifier, monotonic() + REQUEST_TIMEOUT)
            provider.send(message("call_service", service=service, args=args, id=token))
            return
        try:
            values = self.service(service, args)
            if service == "/puppy_control/runActionGroup" and args.get("wait") is True:
                self.waiting = peer, identifier, self.puppy.action_serial
                return
            self.reply(peer, service, identifier, True, values)
        except ValueError as error:
            self.reply(peer, service, identifier, False, {"message": str(error)})

    def relay_service(self, peer, packet):
        identifier = packet.get("id")
        call = self.calls.get(identifier)
        if call is None or call.provider is not peer or packet.get("service") != call.service:
            raise ValueError("unknown service request")
        values = object_or_empty(packet.get("values", {}), "service response")
        self.calls.pop(identifier)
        self.reply(call.client, call.service, call.client_id, packet.get("result", True) is True, values)

    def service(self, service, args):
        if service.startswith("/rosapi/"):
            return self.discover(service.rsplit("/", 1)[1], args)
        if service == "/sim/scenario":
            action = args.get("action", "get")
            if action == "get":
                return {"scenario": self.scenario_document()}
            if action != "load":
                raise ValueError("scenario action must be get or load")
            scenario = validate_scenario(args.get("scenario"))
            self.simulator.apply_scenario(scenario)
        elif service == "/sim/map_io":
            action = args.get("action")
            if action == "export":
                return {"grid": self.latest.get("/map") or export_grid(self.simulator, self.runtime.sim_time_ns)}
            if action == "import":
                grid = args.get("grid")
                import_grid(self.simulator, grid)
                self.puppy.mapper.grid = self.simulator.grid.copy()
                self.puppy.mapper.known_map = True
                self.puppy.mapping, self.puppy.known_map = True, True
                return {"success": True, "width": grid["info"]["width"], "height": grid["info"]["height"]}
            raise ValueError("map_io action must be import or export")
        elif service == "/sim/mapping_source":
            source = args.get("source")
            self.mapping_session.select_source(source)
            if source == "scan_match":
                self.external_map = None
                self.external_localization = None
                self.puppy.mapping, self.puppy.known_map = True, False
                self.puppy.mapper = ScanMapper(self.simulator)
            elif source == "ground_truth":
                self.external_map = None
                self.external_localization = None
            return {"success": True, "source": source}
        elif service == "/sim/entities":
            if args.get("action", "list") != "list":
                raise ValueError("entities action must be list")
            return {"entities": [asdict(item) for item in self.puppy.objects.values()]}
        elif service == "/sim/pause":
            self.runtime.pause()
            self.publish_runtime_status()
            return {"success": True, "message": "simulation paused"}
        elif service == "/sim/resume":
            self.runtime.resume()
            self.publish_runtime_status()
            return {"success": True, "message": "simulation running"}
        elif service == "/sim/set_rate":
            rate = self.runtime.set_rate(args.get("rate"))
            self.publish_runtime_status()
            return {"success": True, "rate": rate}
        elif service == "/sim/step":
            self.runtime.pause()
            advanced = self.runtime.advance(force=True)
            if advanced:
                self.publish_clock()
                if self.simulator.ticks % SAMPLE_TICKS == 0:
                    self.publish_samples()
                elif self.puppy.mech.display_clip != "idle":
                    self.publish_mech()
            self.publish_runtime_status(include_clock=False)
            self.action_updates(self.runtime.sim_time_ns)
            return {"success": True, "steps": 1, "sim_time_ns": self.runtime.sim_time_ns}
        elif service in COURSE_SERVICES:
            fixture_snapshot = None
            if service == "/sim/fixtures" and isinstance(args.get("id"), str):
                fixture_snapshot = {key: asdict(item) for key, item in self.puppy.objects.items()}
            previous_nav = self.puppy.nav
            if service == "/puppy_control/runActionGroup":
                self.puppy.action_definition(args.get("name"))
                self.take_control("pose")
            elif service == "/sim/actions/cancel":
                self.take_control("pose")
            elif service == "/puppy_control/go_home":
                self.take_control("manual")
                self.take_control("pose")
            elif service in SKILL_CONTROLS:
                self.take_control("skill")
            values = self.puppy.service(service, args)
            if service in MECH_SERVICES:
                self.publish_mech()
            if service == "/sim/actions/cancel":
                self.emit("/sim/actions/state", {"data": self.puppy.action_status})
            if fixture_snapshot is not None:
                identity = args["id"]
                if args.get("remove") is True:
                    fixture_snapshot.pop(identity, None)
                else:
                    fixture_snapshot[identity] = asdict(self.puppy.objects[identity])
            if previous_nav is not None and self.puppy.nav is None:
                self.preempt("nav")
            if service in ("/sim/mapping", "/sim/localizer"):
                self.clear_map()
            return values
        elif service == "/sim/reset":
            fixture_snapshot = {key: asdict(item) for key, item in self.puppy.objects.items()}
            self.simulator.reset()
        elif service == "/sim/configure":
            previous = self.simulator.run
            self.simulator.configure(args)
            if self.simulator.run == previous:
                return {"success": True}
        elif service != "/sim/scenario":
            raise ValueError("unknown service")
        self.take_control("reset")
        self.puppy.reset()
        if service == "/sim/scenario":
            self.puppy.load_scenario_fixtures(scenario["fixtures"])
        elif service == "/sim/reset":
            self.restore_fixture_snapshot(fixture_snapshot)
        for topic in ("/sim/state", "/sim/puppy", "/sim/map", "/plan", "/sim/speech", "/sim/speech/heard",
                      "/sim/vision/external_result", "/sim/gesture/recognized", "/sim/actions/state"):
            self.latest.pop(topic, None)
        self.clear_map()
        self.publish_runtime_status()
        self.publish_mech()
        return {"success": True}

    def restore_fixture_snapshot(self, fixtures):
        self.puppy.objects = {identity: Fixture(**item) for identity, item in fixtures.items()}
        self.puppy.holding = None
        self.puppy.update_collision_objects()

    def scenario_document(self):
        return {
            "version": 1,
            "layout": self.simulator.layout,
            "seed": self.simulator.seed,
            "initial_pose": asdict(self.simulator.start_pose),
            "sensor": self.simulator.settings.copy(),
            "fixtures": [asdict(item) for item in self.puppy.objects.values()],
        }

    def clear_map(self):
        for topic in EXTERNAL:
            self.latest.pop(topic, None)

    def discover(self, operation, args):
        if operation == "topics":
            return {"topics": list(self.topics), "types": list(self.topics.values())}
        if operation == "topic_type":
            topic = name(args.get("topic"), "topic")
            return {"type": self.topics.get(topic, "")}
        if operation == "nodes":
            return {"nodes": ["/virtual_puppypi", "/rosapi", *sorted(peer.node for peer in self.peers)]}
        if operation == "services":
            return {"services": [*SERVICES, *self.services]}
        if operation == "service_type":
            service = name(args.get("service"), "service")
            return {"type": SERVICES.get(service) or self.services.get(service, (None, ""))[1]}
        if operation == "action_servers":
            return {"action_servers": [*COURSE_ACTIONS, *self.actions]}
        if operation == "action_type":
            action = name(args.get("action"), "action")
            return {"type": COURSE_ACTIONS.get(action) or self.actions.get(action, (None, ""))[1]}
        if operation in ("publishers", "subscribers"):
            topic = name(args.get("topic"), "topic")
            if operation == "publishers":
                nodes = [peer.node for peer in self.peers if topic in peer.advertised]
                if topic in TOPICS and topic not in COURSE_WRITES | VELOCITY:
                    nodes.insert(0, "/virtual_puppypi")
            else:
                nodes = [peer.node for peer in self.peers if topic in peer.subscriptions]
                if topic in COURSE_WRITES | VELOCITY:
                    nodes.insert(0, "/virtual_puppypi")
            return {operation: sorted(nodes)}
        if operation == "get_param_names":
            return {"names": sorted(self.params)}
        if operation not in ("get_param", "has_param", "delete_param", "set_param"):
            raise ValueError("unknown rosapi operation")
        key = name(args.get("name"), "parameter")
        if operation == "get_param":
            return {"value": self.params.get(key, args.get("default", "null"))}
        if operation == "has_param":
            return {"exists": key in self.params}
        if operation == "delete_param":
            self.params.pop(key, None)
            return {}
        value = args.get("value")
        if isinstance(value, str):
            value = json.loads(value, parse_constant=reject_constant)
        self.params[key] = json.dumps(value, allow_nan=False)
        return {}

    def action(self, peer, packet):
        action, identifier = name(packet.get("action"), "action"), packet.get("id")
        operation = packet["op"]
        if operation in ("action_result", "action_feedback"):
            goal = self.action_calls.get(identifier)
            if goal is None or goal.provider is not peer or goal.action != action:
                raise ValueError("unknown action goal")
            values = object_or_empty(packet.get("values", {}), "action values")
            if operation == "action_feedback":
                self.feedback(goal, values)
            else:
                status = packet.get("status", 4 if packet.get("result", True) is True else 6)
                if type(status) is not int or status not in (4, 5, 6):
                    raise ValueError("action result status must be succeeded (4), canceled (5), or aborted (6)")
                self.action_calls.pop(identifier)
                self.action_result(goal, status, values)
            return
        if operation == "cancel_action_goal":
            for goal in list(self.goals.values()) + list(self.action_calls.values()):
                if goal.client is peer and goal.identifier == identifier and goal.action == action:
                    self.cancel_goal(goal)
                    return
            raise ValueError("no active goal with this id")
        spec = COURSE_ACTIONS.get(action) or self.actions.get(action, (None, None))[1]
        if spec is None or typename(packet.get("action_type", spec), "action") != spec:
            raise ValueError("unknown action or mismatched type")
        args = object_or_empty(packet.get("args", {}), "action goal")
        token = f"goal:{next(self.sequence)}"
        goal = Goal(peer, identifier or token, action, packet.get("feedback") is True)
        if action in self.actions:
            if len(self.action_calls) >= 128:
                raise ValueError("too many pending action goals")
            provider, _ = self.actions[action]
            if any(item.client is peer and item.action == action and item.identifier == goal.identifier
                   for item in self.action_calls.values()):
                raise ValueError("an action goal with this id is already active")
            goal.provider = provider
            goal.deadline = monotonic() + REQUEST_TIMEOUT
            self.action_calls[token] = goal
            provider.send(message("send_action_goal", id=token, action=action, action_type=spec, args=args, feedback=goal.feedback))
            return
        if action == "/sim/run_action":
            group = "pose"
            self.puppy.action_definition(args.get("name"))
            self.take_control(group)
            self.puppy.start_action(args.get("name"))
            goal.serial = self.puppy.action_serial
        else:
            group = "nav"
            self.take_control("navigation")
            targets = [args.get("pose")] if action == "/navigate_to_pose" else args.get("poses")
            if isinstance(targets, dict):
                targets = targets.get("goals")
            self.puppy.start_nav(targets)
        goal.group = group
        self.goals[group] = goal

    @staticmethod
    def feedback(goal, values):
        if goal.feedback:
            goal.client.send(message("action_feedback", action=goal.action, id=goal.identifier, values=values))

    def action_result(self, goal, status, values):
        if goal.client in self.peers:
            goal.client.send(message("action_result", action=goal.action, id=goal.identifier,
                                     status=status, result=status == 4, values=values))

    def cancel_goal(self, goal):
        if goal.provider:
            for token, pending in self.action_calls.items():
                if pending is goal:
                    goal.provider.send(message("cancel_action_goal", action=goal.action, id=token))
                    self.action_calls.pop(token)
                    break
            self.action_result(goal, 5, {"message": "goal cancelled"})
        else:
            self.preempt(goal.group)

    def take_control(self, source):
        """Apply the shared control policy before changing a motion channel.

        Manual velocity stops navigation and autonomous skills. A new
        navigation request replaces the previous navigation request. Posture
        actions replace only posture actions, so they can run beside navigation.
        Reset cancels both action groups.
        """
        if source == "manual":
            self.preempt("nav")
            self.puppy.manual_override()
        elif source == "navigation":
            self.preempt("nav")
        elif source == "pose":
            self.preempt("pose")
        elif source == "reset":
            self.preempt("nav")
            self.preempt("pose")
        elif source == "skill":
            self.preempt("nav")
        else:
            raise ValueError(f"unknown control source: {source}")

    def preempt(self, group):
        goal = self.goals.pop(group, None)
        if group == "nav" and goal:
            self.puppy.stop_nav()
        elif group == "pose":
            self.puppy.cancel_action()
            if self.waiting:
                peer, identifier, _ = self.waiting
                self.waiting = None
                self.reply(peer, "/puppy_control/runActionGroup", identifier, False, {"message": "action interrupted"})
        if goal:
            self.action_result(goal, 5, {"message": "goal cancelled"})

    def tick(self, stamp=None):
        """Run one wall-scheduled tick; message timestamps use simulation time."""
        advanced = self.runtime.advance()
        if advanced:
            stamp = self.runtime.sim_time_ns
            self.publish_clock()
            if self.simulator.ticks % SAMPLE_TICKS == 0:
                self.publish_samples(stamp)
        now = monotonic()
        self.flush_pending_samples(now)
        for identifier, call in list(self.calls.items()):
            if now > call.deadline:
                self.calls.pop(identifier)
                self.reply(call.client, call.service, call.client_id, False, {"message": "service timed out"})
        self.action_updates(stamp)

    def publish_samples(self, stamp=None):
        if stamp is None:
            stamp = self.runtime.sim_time_ns
        wanted = set().union(*(peer.subscriptions for peer in self.peers))
        externally_authorized = self.external_map is not None or self.mapping_session.source in (
            "ground_truth", "slam_toolbox", "amcl",
        )
        samples = self.runtime.sample(stamp, wanted, external_map=externally_authorized)
        if self.mapping_session.source == "ground_truth":
            truth, odom = self.simulator.truth, self.simulator.odom
            yaw = truth.yaw - odom.yaw
            x = truth.x - (odom.x * cos(yaw) - odom.y * sin(yaw))
            y = truth.y - (odom.x * sin(yaw) + odom.y * cos(yaw))
            samples.setdefault("/tf", {"transforms": []})["transforms"].insert(
                0, transform(stamp, "map", "odom", vector(x, y), yaw))
            known = ScanMapper(self.simulator, known_map=True)
            samples["/map"] = self.simulator.make_grid(
                stamp, "map", known.grid, header(stamp, "map")["stamp"])
        elif self.external_localization is not None and self.mapping_session.source in ("slam_toolbox", "amcl"):
            pose = self.external_localization.get("pose", {})
            position, orientation = pose.get("position", {}), pose.get("orientation", {})
            map_yaw = 2 * atan2(orientation.get("z", 0), orientation.get("w", 1))
            yaw = map_yaw - self.simulator.odom.yaw
            x = position.get("x", 0) - (self.simulator.odom.x * cos(yaw) - self.simulator.odom.y * sin(yaw))
            y = position.get("y", 0) - (self.simulator.odom.x * sin(yaw) + self.simulator.odom.y * cos(yaw))
            samples.setdefault("/tf", {"transforms": []})["transforms"].insert(
                0, transform(stamp, "map", "odom", vector(x, y), yaw))
        for topic, data in samples.items():
            if topic != "/clock":
                self.emit(topic, data)

    def publish_clock(self):
        stamp = self.runtime.sim_time_ns
        self.emit("/clock", {"clock": header(stamp, "")["stamp"]})

    def publish_mech(self):
        snapshot = self.puppy.mech.snapshot(self.simulator.ticks, self.runtime.sim_time_ns)
        self.emit(MECH_STATE, snapshot, keep_latest=True)
        for topic, sample in telemetry_samples(snapshot):
            self.emit(topic, sample, keep_latest=True)

    def publish_runtime_status(self, *, include_clock=True):
        stamp = self.runtime.sim_time_ns
        if include_clock:
            self.publish_clock()
        self.emit("/sim/state", {
            **self.simulator.state(), "sim_time_ns": stamp,
            "paused": self.runtime.paused, "rate": self.runtime.rate,
        })

    def action_updates(self, stamp):
        now = monotonic()
        for token, pending in list(self.action_calls.items()):
            if pending.deadline is not None and now >= pending.deadline:
                self.action_calls.pop(token)
                if pending.provider in self.peers:
                    pending.provider.send(message("cancel_action_goal", action=pending.action, id=token))
                self.action_result(pending, 6, {"message": "action provider timed out"})
        if self.waiting and (self.puppy.action is None or self.waiting[2] != self.puppy.action_serial):
            peer, identifier, serial = self.waiting
            self.waiting = None
            completed = serial == self.puppy.action_serial
            self.reply(peer, "/puppy_control/runActionGroup", identifier, completed,
                       {"success": completed, "message": "action complete" if completed else "action interrupted"})
        goal = self.goals.get("pose")
        if goal:
            if self.puppy.action_serial != goal.serial:
                self.goals.pop("pose")
                self.action_result(goal, 5, {"message": "action interrupted"})
            elif self.puppy.action is None:
                self.goals.pop("pose")
                self.action_result(goal, 4, {"message": "action complete"})
            else:
                span = max(1, self.puppy.action_end - self.puppy.action_started)
                self.feedback(goal, {"progress": min(1, (self.simulator.ticks - self.puppy.action_started) / span)})
        goal = self.goals.get("nav")
        if goal:
            navigator = self.puppy.nav
            if navigator is None:
                status, detail = self.puppy.nav_outcome or (5, "goal cancelled")
                self.goals.pop("nav")
                self.action_result(goal, status, {"error_code": 0 if status == 4 else 1, "error_msg": detail})
            else:
                pose = self.simulator.truth
                distance = ((navigator.goal.x - pose.x) ** 2 + (navigator.goal.y - pose.y) ** 2) ** 0.5
                ns = round((self.simulator.ticks - navigator.started) * TICK * 1e9)
                self.feedback(goal, {
                    "current_pose": {"header": header(stamp, "map"), "pose": pose.pose()},
                    "navigation_time": header(ns, "")["stamp"], "distance_remaining": distance,
                    "number_of_poses_remaining": len(navigator.remaining) + 1, "number_of_recoveries": 0,
                })

    def static_transforms(self, stamp):
        return self.runtime.static_transforms(stamp)
