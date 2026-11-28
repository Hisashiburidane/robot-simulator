"""Verify native ROS 2 Humble topics, TF, clock and closed-loop velocity control."""

import argparse
import json
from math import hypot, isclose
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, JointState, LaserScan
from tf2_msgs.msg import TFMessage
from websockets.sync.client import connect


class SmokeTest(Node):
    def __init__(self, require_camera):
        super().__init__("puppypi_ros2_smoke_test",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.messages = {"scan": None, "odom": None, "imu": None, "joint_states": None,
                         "clock": None, "tf": None, "tf_static": None, "map": None}
        self.tf_edges = set()
        self.create_subscription(LaserScan, "/puppypi/scan", lambda msg: self.save("scan", msg), qos_profile_sensor_data)
        self.create_subscription(Odometry, "/puppypi/odom", lambda msg: self.save("odom", msg), 10)
        self.create_subscription(Imu, "/puppypi/imu/data", lambda msg: self.save("imu", msg), qos_profile_sensor_data)
        self.create_subscription(JointState, "/puppypi/joint_states", lambda msg: self.save("joint_states", msg), 10)
        self.create_subscription(Clock, "/clock", lambda msg: self.save("clock", msg), 10)
        self.create_subscription(TFMessage, "/puppypi/tf", self.receive_tf, 50)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, "/puppypi/tf_static", lambda msg: self.save("tf_static", msg), durable)
        self.create_subscription(OccupancyGrid, "/puppypi/map", lambda msg: self.save("map", msg), durable)
        self.command_pub = self.create_publisher(Twist, "/puppypi/cmd_vel", 10)
        self.camera_topics = ("image_raw", "image_raw/compressed", "camera_info") if require_camera else ()
        for topic, message_type in zip(self.camera_topics, (Image, CompressedImage, CameraInfo)):
            self.messages[topic] = None
            self.create_subscription(message_type, f"/puppypi/{topic}",
                                     lambda msg, name=topic: self.save(name, msg), qos_profile_sensor_data)

    def save(self, name, message):
        self.messages[name] = message

    def receive_tf(self, message):
        self.save("tf", message)
        self.tf_edges.update((item.header.frame_id, item.child_frame_id) for item in message.transforms)

    def spin_until(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return predicate()

    def execute(self, require_map=False, bridge_url=None):
        required = ("scan", "odom", "imu", "joint_states", "clock", "tf", "tf_static") + self.camera_topics
        if not self.spin_until(lambda: all(self.messages[name] is not None for name in required), 15):
            missing = [name for name in required if self.messages[name] is None]
            raise RuntimeError(f"native ROS 2 messages did not arrive: {', '.join(missing)}")

        scan = self.messages["scan"]
        static_children = {item.child_frame_id for item in self.messages["tf_static"].transforms}
        expected_static = {"puppypi/laser", "puppypi/imu_link", "puppypi/ultrasonic_link",
                           "puppypi/camera_optical_frame"}
        if scan.header.frame_id != "puppypi/laser" or not scan.ranges:
            raise RuntimeError("LaserScan fields or namespaced frame are invalid")
        if not expected_static <= static_children:
            raise RuntimeError(f"static sensor TF is incomplete: {sorted(static_children)}")
        # SLAM and the adapter publish separate TF messages and can be discovered in either order.
        if not self.spin_until(lambda: ("puppypi/odom", "puppypi/base_link") in self.tf_edges, 5):
            raise RuntimeError("dynamic odom-to-base_link TF did not arrive")
        if self.camera_topics:
            self.check_camera()

        start = self.messages["odom"].pose.pose.position
        sim_time_start = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + 2.5
        next_command = 0.0
        command = Twist()
        command.linear.x = 0.25
        try:
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_command:
                    self.command_pub.publish(command)
                    next_command = now + 0.1
                rclpy.spin_once(self, timeout_sec=0.03)
        finally:
            self.command_pub.publish(Twist())
        end = self.messages["odom"].pose.pose.position
        displacement = hypot(end.x - start.x, end.y - start.y)
        sim_time_end = self.get_clock().now().nanoseconds
        if displacement < 0.08:
            raise RuntimeError(f"ROS 2 /cmd_vel moved simulated odometry only {displacement:.3f} m")
        if sim_time_end <= sim_time_start:
            raise RuntimeError(f"use_sim_time clock did not advance: {sim_time_start} -> {sim_time_end}")
        map_relayed = False
        if require_map:
            if not self.spin_until(self.slam_ready, 25):
                raise RuntimeError("SLAM Toolbox did not publish a populated /puppypi/map and map-to-odom TF")
            if bridge_url:
                self.check_map_relay(bridge_url)
                map_relayed = True

        return {
            "distribution": "ROS 2 Humble", "robot_connected": False,
            "topics": {name: True for name in required},
            "scan_frame": scan.header.frame_id, "scan_rays": len(scan.ranges),
            "static_tf_frames": sorted(static_children),
            "odom_command_delta_m": displacement,
            "use_sim_time_elapsed_ns": sim_time_end - sim_time_start,
            "slam_map_received": self.messages["map"] is not None,
            "slam_map_relayed": map_relayed,
            "clock_nanoseconds": self.messages["clock"].clock.sec * 1_000_000_000 + self.messages["clock"].clock.nanosec,
            "passed": True,
        }

    def check_camera(self):
        image = self.messages["image_raw"]
        compressed = self.messages["image_raw/compressed"]
        info = self.messages["camera_info"]
        if any(msg.header.frame_id != "puppypi/camera_optical_frame" for msg in (image, compressed, info)):
            raise RuntimeError("camera messages have inconsistent optical frames")
        if (image.width, image.height) != (info.width, info.height) or image.width <= 0 or image.height <= 0:
            raise RuntimeError("image dimensions do not match the camera calibration")
        if image.encoding != "rgb8" or image.step != image.width * 3 or len(image.data) != image.step * image.height:
            raise RuntimeError("camera image is not a complete RGB8 frame")
        if bytes(compressed.data[:8]) != b"\x89PNG\r\n\x1a\n":
            raise RuntimeError("compressed camera image does not have a PNG header")

    def slam_ready(self):
        grid = self.messages["map"]
        return (grid is not None and grid.header.frame_id == "puppypi/map"
                and grid.info.width > 0 and grid.info.height > 0
                and len(grid.data) == grid.info.width * grid.info.height
                and any(cell >= 0 for cell in grid.data)
                and ("puppypi/map", "puppypi/odom") in self.tf_edges)

    def check_map_relay(self, bridge_url):
        native_grid = self.messages["map"]
        seen_map = False
        pose_updates = 0
        with connect(bridge_url, open_timeout=3, max_size=4 * 1024 * 1024) as socket:
            for topic in ("/map", "/sim/localization"):
                socket.send(json.dumps({"op": "subscribe", "topic": topic}))
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                try:
                    packet = json.loads(socket.recv(timeout=max(0, deadline - time.monotonic())))
                except TimeoutError:
                    break
                if packet.get("op") != "publish" or packet["msg"]["header"]["frame_id"] != "map":
                    continue
                message = packet["msg"]
                if packet["topic"] == "/map":
                    # The SLAM grid uses a different resolution from the simulator's internal mapper.
                    seen_map |= isclose(message["info"]["resolution"], native_grid.info.resolution, rel_tol=1e-6)
                elif packet["topic"] == "/sim/localization":
                    # The first packet may be a cached pose from before SLAM took over.
                    pose_updates += 1
                if seen_map and pose_updates >= 2:
                    return
        raise RuntimeError(f"WebSocket did not receive both SLAM outputs (map={seen_map}, pose updates={pose_updates})")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("runs/ros2-smoke.json"))
    parser.add_argument("--require-map", action="store_true")
    parser.add_argument("--require-camera", action="store_true")
    parser.add_argument("--bridge-url", help="Verify the SLAM results sent back to this WebSocket")
    args = parser.parse_args()
    rclpy.init()
    node = SmokeTest(args.require_camera)
    try:
        result = node.execute(require_map=args.require_map, bridge_url=args.bridge_url)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
