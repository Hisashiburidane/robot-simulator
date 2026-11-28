"""Verify native ROS 2 Humble topics, TF, clock and closed-loop velocity control."""

import argparse
import json
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, LaserScan
from tf2_msgs.msg import TFMessage


class SmokeTest(Node):
    def __init__(self):
        super().__init__("puppypi_ros2_smoke_test",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.messages = {"scan": None, "odom": None, "imu": None, "joint_states": None,
                         "clock": None, "tf": None, "tf_static": None, "map": None}
        self.create_subscription(LaserScan, "/puppypi/scan", lambda msg: self.save("scan", msg), qos_profile_sensor_data)
        self.create_subscription(Odometry, "/puppypi/odom", lambda msg: self.save("odom", msg), 10)
        self.create_subscription(Imu, "/puppypi/imu/data", lambda msg: self.save("imu", msg), qos_profile_sensor_data)
        self.create_subscription(JointState, "/puppypi/joint_states", lambda msg: self.save("joint_states", msg), 10)
        self.create_subscription(Clock, "/clock", lambda msg: self.save("clock", msg), 10)
        self.create_subscription(TFMessage, "/puppypi/tf", lambda msg: self.save("tf", msg), 50)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, "/puppypi/tf_static", lambda msg: self.save("tf_static", msg), durable)
        self.create_subscription(OccupancyGrid, "/puppypi/map", lambda msg: self.save("map", msg), durable)
        self.command_pub = self.create_publisher(Twist, "/puppypi/cmd_vel", 10)

    def save(self, name, message):
        self.messages[name] = message

    def spin_until(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return predicate()

    def execute(self, require_map=False):
        required = ("scan", "odom", "imu", "joint_states", "clock", "tf", "tf_static")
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
        if not any(item.header.frame_id == "puppypi/odom" and item.child_frame_id == "puppypi/base_link"
                   for item in self.messages["tf"].transforms):
            raise RuntimeError("dynamic odom-to-base_link TF did not arrive")

        start_x = self.messages["odom"].pose.pose.position.x
        sim_time_start = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + 2.5
        next_command = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_command:
                command = Twist()
                command.linear.x = 0.25
                self.command_pub.publish(command)
                next_command = now + 0.1
            rclpy.spin_once(self, timeout_sec=0.03)
        stop = Twist()
        self.command_pub.publish(stop)
        end_x = self.messages["odom"].pose.pose.position.x
        sim_time_end = self.get_clock().now().nanoseconds
        if end_x - start_x < 0.08:
            raise RuntimeError(f"ROS 2 /cmd_vel did not move simulated odometry: {start_x:.3f} -> {end_x:.3f}")
        if sim_time_end <= sim_time_start:
            raise RuntimeError(f"use_sim_time clock did not advance: {sim_time_start} -> {sim_time_end}")
        if require_map and not self.spin_until(lambda: self.messages["map"] is not None, 25):
            raise RuntimeError("SLAM Toolbox did not publish an OccupancyGrid on /puppypi/map")
        if require_map and self.messages["map"].header.frame_id != "puppypi/map":
            raise RuntimeError(f"SLAM map frame is not namespaced: {self.messages['map'].header.frame_id}")

        return {
            "distribution": "ROS 2 Humble", "robot_connected": False,
            "topics": {name: True for name in required},
            "scan_frame": scan.header.frame_id, "scan_rays": len(scan.ranges),
            "static_tf_frames": sorted(static_children),
            "odom_command_delta_m": end_x - start_x,
            "use_sim_time_elapsed_ns": sim_time_end - sim_time_start,
            "slam_map_received": self.messages["map"] is not None,
            "clock_nanoseconds": self.messages["clock"].clock.sec * 1_000_000_000 + self.messages["clock"].clock.nanosec,
            "passed": True,
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("runs/ros2-smoke.json"))
    parser.add_argument("--require-map", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    node = SmokeTest()
    try:
        result = node.execute(require_map=args.require_map)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
