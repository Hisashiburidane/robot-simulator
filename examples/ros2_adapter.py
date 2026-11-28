"""Expose the simulated sensors and controls to a native ROS 2 graph."""

import argparse
from base64 import b64decode
from contextlib import suppress
import json
from math import inf, nan
import os

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.set_message import set_message_fields
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, JointState, LaserScan, Range
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
from websockets.exceptions import ConnectionClosed
from websockets.sync.client import connect


class SimulatorAdapter(Node):
    def __init__(self, socket, cmd_topic, camera, namespace="", ground_truth=False):
        super().__init__("puppypi_sim_adapter", namespace=namespace)
        self.socket = socket
        self.cmd_topic = cmd_topic
        self.namespace = self.get_namespace().strip("/")
        self.map_frame = None
        # TODO(L3-02): Run the Humble sensor, timing and QoS checks, including the optional camera.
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
        }
        if camera:
            outputs.update({
                "/image_raw": (Image, qos_profile_sensor_data),
                "/image_raw/compressed": (CompressedImage, qos_profile_sensor_data),
                "/camera_info": (CameraInfo, qos_profile_sensor_data),
            })
        if ground_truth:
            outputs["/sim/ground_truth"] = (Odometry, 10)
        self.outputs = {}
        for topic, (kind, qos) in outputs.items():
            self.outputs[topic] = (kind, self.create_publisher(kind, self.topic_name(topic), qos))
            socket.send(json.dumps({"op": "subscribe", "topic": topic}))

        self.create_subscription(Twist, self.topic_name(cmd_topic), self.command, 10)
        self.create_subscription(OccupancyGrid, self.topic_name("/map"), self.map, latched)
        self.tf_buffer = Buffer()
        # Humble's TransformListener subscribes to the global TF topics.
        self.create_subscription(TFMessage, self.topic_name("/tf"), self.receive_tf, 50)
        self.create_subscription(TFMessage, self.topic_name("/tf_static"), self.receive_static_tf, latched)
        self.create_timer(0.01, self.read)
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
        if self.namespace and topic != "/clock":
            return f"/{self.namespace}/{topic.lstrip('/')}"
        return topic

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
            if packet["op"] == "status":
                self.get_logger().warning(packet["msg"])
            if packet["op"] != "publish":
                continue
            kind, publisher = self.outputs[packet["topic"]]
            data = packet["msg"]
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
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    try:
        with connect(args.url, open_timeout=3, max_size=4 * 1024 * 1024) as socket:
            adapter = SimulatorAdapter(socket, args.cmd_topic, args.camera, args.namespace, args.ground_truth)
            try:
                rclpy.spin(adapter)
            finally:
                adapter.destroy_node()
    except (ConnectionClosed, OSError) as error:
        raise SystemExit(f"Simulator connection closed: {error}") from error
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    with suppress(KeyboardInterrupt, ExternalShutdownException):
        main()
