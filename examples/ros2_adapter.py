"""Expose the simulated sensors and controls to a native ROS 2 graph."""

import argparse
from base64 import b64decode
from contextlib import suppress
from dataclasses import asdict
import json
from math import inf, nan
import os
from time import monotonic, monotonic_ns

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.clock import Clock as RosClock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, JointState, LaserScan, Range, RelativeHumidity, Temperature
from std_msgs.msg import Bool, ColorRGBA, Float64, String, UInt8MultiArray, UInt16
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
from websockets.exceptions import ConnectionClosed
from websockets.sync.client import connect

from sim.mech import ADAPTER_NODE, FOLD_ACTION, MECH_STATE, MECH_TELEMETRY, telemetry_samples
from sim.mech_devices import RVF_SCAN
from sim.perception import fixtures
from sim.ros_names import REMAPS_ENV, RosNames, parse_remaps
from sim.world import WORLD


class SimulatorAdapter(Node):
    def __init__(self, socket, cmd_topic, camera, namespace="", ground_truth=False, *, learning=False, remaps=None):
        super().__init__(ADAPTER_NODE.lstrip("/"), namespace=namespace)
        self.socket = socket
        self.cmd_topic = cmd_topic
        self.namespace = self.get_namespace().strip("/")
        self.names = RosNames(self.namespace, remaps)
        self.map_frame = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        outputs = {
            "/clock": (Clock, 10),
            "/tf": (TFMessage, 50),
            "/tf_static": (TFMessage, latched),
            "/odom": (Odometry, 10),
            "/scan": (LaserScan, qos_profile_sensor_data),
            "/imu/data": (Imu, qos_profile_sensor_data),
            "/joint_states": (JointState, 10),
            "/ultrasonic": (Range, qos_profile_sensor_data),
            "/touch": (Bool, 10),
            "/sim/temperature": (Temperature, 10),
            "/sim/humidity": (RelativeHumidity, 10),
            "/sim/led/color": (ColorRGBA, 10),
        }
        camera_outputs = {}
        if camera:
            camera_outputs = {
                "/image_raw": (Image, qos_profile_sensor_data),
                "/image_raw/compressed": (CompressedImage, qos_profile_sensor_data),
                "/camera_info": (CameraInfo, qos_profile_sensor_data),
            }
            outputs.update(camera_outputs)
        if ground_truth:
            outputs["/sim/ground_truth"] = (Odometry, 10)
        if learning:
            outputs.update({
                "/sim/matrix/columns": (UInt8MultiArray, 10),
                "/sim/buzzer/frequency": (UInt16, 10),
                "/sim/mech/bay/opening": (Float64, 10),
                "/sim/mech/light/active": (Bool, 10),
                "/sim/speech": (String, 10),
                "/sim/speech/heard": (String, 10),
                "/sim/speech/tts_request": (String, 10),
                "/sim/vision/external_result": (String, 10),
                "/sim/gesture/recognized": (String, 10),
                "/sim/actions/state": (String, 10),
            })
        controls = {
            "/sim/torch": Bool,
            "/sim/environment/set_temperature": Float64,
            "/sim/environment/set_humidity": Float64,
        }
        services = {}
        self.mech_ros = None
        if learning:
            from examples.mech_ros import OUTPUTS, SERVICES, MechRos

            outputs.update(OUTPUTS)
            outputs[RVF_SCAN] = (LaserScan, qos_profile_sensor_data)
            controls.update({
                "/sim/led/set_color": ColorRGBA, "/sim/matrix/set_columns": UInt8MultiArray,
                "/sim/buzzer/beep": UInt16, "/sim/speech/say": String, "/sim/voice": String,
                "/sim/speech/asr_result": String, "/sim/vision/model_result": String,
                "/sim/gesture": String, "/sim/actions/run": String,
                "/sim/mech/light/pulse": Bool,
            })
            services = {
                "/vocal_detect/enable_wakeup": (SetBool, self.set_wakeup),
                "/sim/actions/list": (Trigger, self.list_actions),
                "/sim/actions/cancel": (Trigger, self.cancel_action),
                "/sim/training/load": (Trigger, self.load_training),
                "/sim/patrol/enable": (SetBool, self.skill_service("line_follow", "需要先加载训练场")),
                "/sim/vision/enable_color_detection": (SetBool, self.skill_service("color_detect")),
                "/sim/vision/enable_gesture": (SetBool, self.skill_service("gesture")),
                "/sim/mech/bay/set_open": (SetBool, self.relay_mech_service("/sim/mech/bay/set_open")),
            }
            services.update({name: (kind, self.relay_mech_service(name)) for name, kind in SERVICES.items()})
        graph = outputs.keys() | controls.keys() | services.keys() | {cmd_topic, "/map"}
        self.names.validate_endpoints(graph | ({FOLD_ACTION} if learning else set()))
        self.outputs = {}
        self.camera_topics = camera_outputs if learning else {}
        self.active_camera = set()
        for topic, (kind, qos) in outputs.items():
            self.outputs[topic] = (kind, self.create_publisher(kind, self.topic_name(topic), qos))
            if topic not in self.camera_topics and topic not in MECH_TELEMETRY:
                socket.send(json.dumps({"op": "subscribe", "topic": topic}))
        for topic, kind in controls.items():
            self.create_subscription(kind, self.topic_name(topic), self.topic_relay(topic), 10)
        for service, (kind, callback) in services.items():
            self.create_service(kind, self.topic_name(service), callback)
        if learning:
            self.mech_ros = MechRos(self)
            socket.send(json.dumps({"op": "subscribe", "topic": MECH_STATE}))
            self.create_timer(0.2, self.update_camera_subscriptions)
        self.create_subscription(Twist, self.topic_name(cmd_topic), self.command, 10)
        self.create_subscription(OccupancyGrid, self.topic_name("/map"), self.map, latched)
        self.tf_buffer = Buffer()
        # Humble's TransformListener subscribes to the global TF topics.
        self.create_subscription(TFMessage, self.topic_name("/tf"), self.receive_tf, 50)
        self.create_subscription(TFMessage, self.topic_name("/tf_static"), self.receive_static_tf, latched)
        self.create_timer(0.01, self.read, clock=RosClock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(0.2, self.localization)

    def receive_tf(self, message):
        for transform in message.transforms:
            self.tf_buffer.set_transform(transform, "ros2")

    def receive_static_tf(self, message):
        for transform in message.transforms:
            self.tf_buffer.set_transform_static(transform, "ros2")

    def publish_remote(self, topic, msg):
        data = message_to_ordereddict(msg)
        self.namespace_frames(data, remove=True)
        self.socket.send(json.dumps({"op": "publish", "topic": topic, "msg": data}))

    def topic_name(self, topic):
        return self.names.resolve(topic)

    def frame_name(self, frame):
        return f"{self.namespace}/{frame}" if self.namespace else frame

    def namespace_frames(self, value, *, remove=False):
        if isinstance(value, dict):
            for key, item in value.items():
                if key in ("frame_id", "child_frame_id") and isinstance(item, str) and item:
                    prefix = f"{self.namespace}/"
                    if remove and item.startswith(prefix):
                        value[key] = item[len(prefix):]
                    elif not remove and self.namespace and not item.startswith(prefix):
                        value[key] = prefix + item
                else:
                    self.namespace_frames(item, remove=remove)
        elif isinstance(value, list):
            for item in value:
                self.namespace_frames(item, remove=remove)

    def topic_relay(self, topic):
        def relay(msg):
            self.publish_remote(topic, msg)
        return relay

    def set_wakeup(self, request, response):
        try:
            response.success, values = self.remote_call("/vocal_detect/enable_wakeup", {"data": request.data})
            response.message = values.get("message", "")
        except TimeoutError:
            response.success = False
            response.message = "simulator request timed out"
        return response

    def relay_mech_service(self, service):
        def relay(request, response):
            return self.complete_service(response, service, message_to_ordereddict(request))
        return relay

    def list_actions(self, _request, response):
        try:
            ok, values = self.remote_call("/sim/capabilities", {})
        except TimeoutError:
            response.message = "模拟器响应超时"
            return response
        response.success = ok
        response.message = ", ".join(values["actions"]) if ok else values.get("message", "无法读取动作列表")
        return response

    def cancel_action(self, _request, response):
        return self.complete_service(response, "/sim/actions/cancel", {})

    def update_camera_subscriptions(self):
        desired = {topic for topic in self.camera_topics if self.outputs[topic][1].get_subscription_count()}
        for topic in desired - self.active_camera:
            self.socket.send(json.dumps({"op": "subscribe", "topic": topic}))
        for topic in self.active_camera - desired:
            self.socket.send(json.dumps({"op": "unsubscribe", "topic": topic}))
        self.active_camera = desired

    def remote_call(self, service, args):
        # ROS callbacks and the read timer share the single-threaded executor.
        # Continue relaying samples while waiting for this short simulator service.
        request_id = f"learning-service-{monotonic_ns()}"
        self.socket.send(json.dumps({"op": "call_service", "service": service, "args": args, "id": request_id}))
        deadline = monotonic() + 2
        while True:
            packet = json.loads(self.socket.recv(timeout=max(0, deadline - monotonic())))
            if packet["op"] == "service_response" and packet.get("id") == request_id:
                return packet["result"], packet.get("values", {})
            self.receive_packet(packet)

    def load_training(self, _request, response):
        try:
            ok, values = self.remote_call("/sim/scenario", {})
        except TimeoutError:
            response.message = "模拟器响应超时"
            return response
        if not ok:
            response.message = values.get("message", "无法读取当前场景")
            return response
        scenario = {
            **values["scenario"], "layout": "training", "initial_pose": WORLD["start"],
            "fixtures": [asdict(item) for item in fixtures("training").values()],
        }
        return self.complete_service(response, "/sim/scenario", {"action": "load", "scenario": scenario})

    def skill_service(self, mode, training_error=None):
        def relay(request, response):
            if request.data and training_error:
                try:
                    ok, values = self.remote_call("/sim/scenario", {})
                except TimeoutError:
                    response.message = "模拟器响应超时"
                    return response
                if not ok or values.get("scenario", {}).get("layout") != "training":
                    response.message = training_error
                    return response
            return self.complete_service(response, "/sim/skills", {"mode": mode if request.data else "idle"})
        return relay

    def complete_service(self, response, service, args):
        try:
            ok, values = self.remote_call(service, args)
        except TimeoutError:
            response.message = "模拟器响应超时"
            return response
        response.success = ok and values.get("success", True)
        response.message = values.get("message", "操作已执行" if response.success else "操作失败")
        return response

    def command(self, msg):
        self.publish_remote(self.cmd_topic, msg)

    def map(self, msg):
        self.map_frame = msg.header.frame_id
        self.publish_remote("/map", msg)

    def localization(self):
        if not self.map_frame:
            return
        try:
            transform = self.tf_buffer.lookup_transform(self.map_frame, self.frame_name("base_link"), Time())
        except TransformException:
            return
        msg = PoseStamped()
        msg.header = transform.header
        msg.pose.position.x = transform.transform.translation.x
        msg.pose.position.y = transform.transform.translation.y
        msg.pose.position.z = transform.transform.translation.z
        msg.pose.orientation = transform.transform.rotation
        self.publish_remote("/sim/localization", msg)

    def read(self):
        for _ in range(50):
            try:
                packet = json.loads(self.socket.recv(timeout=0))
            except TimeoutError:
                break
            self.receive_packet(packet)
        if self.mech_ros:
            self.mech_ros.update()

    def receive_packet(self, packet):
        if packet["op"] == "status":
            self.get_logger().warning(packet["msg"])
        if packet["op"] != "publish":
            return
        if packet["topic"] == MECH_STATE:
            self.mech_ros.snapshot = packet["msg"]
            for topic, data in telemetry_samples(self.mech_ros.snapshot):
                self.publish_sample(topic, data)
            return
        self.publish_sample(packet["topic"], packet["msg"])

    def publish_sample(self, topic, data):
        kind, publisher = self.outputs[topic]
        if kind is TFMessage:
            data["transforms"] = [
                entry for entry in data["transforms"]
                if entry.get("header", {}).get("frame_id") != "map"
            ]
        self.namespace_frames(data)
        if kind is LaserScan:
            maximum = data["range_max"]
            data["ranges"] = [
                nan if value is None else inf if value >= maximum else float(value)
                for value in data["ranges"]
            ]
        elif kind in (Image, CompressedImage):
            data["data"] = list(b64decode(data["data"]))
        msg = kind()
        if kind is TFMessage:
            for entry in data["transforms"]:
                frame = TransformStamped()
                set_message_fields(frame, entry)
                msg.transforms.append(frame)
        elif kind is DiagnosticArray:
            set_message_fields(msg.header, data["header"])
            levels = (DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR, DiagnosticStatus.STALE)
            msg.status = [DiagnosticStatus(**{
                **entry, "level": levels[entry["level"]],
                "values": [KeyValue(**value) for value in entry["values"]],
            }) for entry in data["status"]]
        else:
            set_message_fields(msg, data)
        publisher.publish(msg)


# TODO(L3-01): Confirm package/topic compatibility against the connected PuppyPi firmware.
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="ws://127.0.0.1:9090")
    parser.add_argument("--namespace", default="")
    parser.add_argument("--cmd-topic", default="/cmd_vel", choices=["/cmd_vel", "/cmd_vel_nav"])
    parser.add_argument("--camera", action="store_true", default=os.environ.get("PUPPYPI_CAMERA", "").lower() in ("true", "1"),
                        help="Relay image and camera calibration topics")
    parser.add_argument("--ground-truth", action="store_true", help="Relay simulator truth on /sim/ground_truth")
    parser.add_argument("--learning", action="store_true", help="Enable learning services and on-demand camera")
    parser.add_argument("--remaps", help="JSON map from simulator interface names to native ROS names")
    args, ros_args = parser.parse_known_args()
    config = args.remaps
    if config is None:
        config = os.getenv(REMAPS_ENV, "") if args.learning else ""
    try:
        remaps = parse_remaps(config)
        RosNames(args.namespace, remaps)
    except ValueError as error:
        parser.error(str(error))
    rclpy.init(args=ros_args)
    try:
        with connect(args.url, open_timeout=3, max_size=4 * 1024 * 1024) as socket:
            adapter = SimulatorAdapter(socket, args.cmd_topic, args.camera, args.namespace, args.ground_truth,
                                       learning=args.learning, remaps=remaps)
            try:
                rclpy.spin(adapter)
            finally:
                if adapter.mech_ros:
                    with suppress(ConnectionClosed, OSError):
                        adapter.mech_ros.destroy()
                adapter.destroy_node()
    except (ConnectionClosed, OSError) as error:
        raise SystemExit(f"Simulator connection closed: {error}") from error
    except ValueError as error:
        parser.error(str(error))
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    with suppress(KeyboardInterrupt, ExternalShutdownException):
        main()
