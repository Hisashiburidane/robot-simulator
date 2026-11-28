"""Compare native SLAM Toolbox pose graphs on a closed simulated route."""

import argparse
import json
from math import atan2, cos, hypot, sin
from pathlib import Path
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosidl_runtime_py.convert import message_to_ordereddict
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray
from websockets.sync.client import connect

from examples.puppypi_ros import RobotClient

PREFIX = "/puppypi"
WAYPOINT_TOLERANCE = 0.07


def yaw_of(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def xy(point):
    return point.x, point.y


def pose_graph(message):
    """Recover scan ID pairs from Humble's vertex and edge markers."""
    vertices = {}
    ambiguous = set()
    scan_ids = set()
    for marker in message.markers:
        if marker.action == Marker.ADD and marker.ns == "slam_toolbox":
            scan_ids.add(marker.id)
            position = xy(marker.pose.position)
            if position in vertices:
                ambiguous.add(position)
            vertices[position] = marker.id

    edges = set()
    for marker in message.markers:
        if (marker.action != Marker.ADD or marker.ns != "slam_toolbox_edges"
                or marker.id != 0 or marker.type != Marker.LINE_LIST):
            continue
        for first, second in zip(marker.points[::2], marker.points[1::2]):
            first_xy, second_xy = xy(first), xy(second)
            if first_xy in ambiguous or second_xy in ambiguous:
                continue
            a, b = vertices.get(first_xy), vertices.get(second_xy)
            if a is not None and b is not None and a != b:
                edges.add(tuple(sorted((a, b))))
    return scan_ids, edges


class SlamLoopTest(Node):
    def __init__(self):
        super().__init__("puppypi_slam_loop_test")
        self.truth = self.odom = self.grid = self.map_to_odom = None
        self.scan_ids, self.edges = set(), set()
        self.trajectory = []
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, PREFIX + "/sim/ground_truth", self.receive_truth, 10)
        self.create_subscription(Odometry, PREFIX + "/odom", self.receive_odom, 10)
        self.create_subscription(OccupancyGrid, PREFIX + "/map", self.receive_map, durable)
        self.create_subscription(TFMessage, PREFIX + "/tf", self.receive_tf, 50)
        self.create_subscription(MarkerArray, "/slam_toolbox/graph_visualization", self.receive_graph, 1)
        self.command_pub = self.create_publisher(Twist, PREFIX + "/cmd_vel", 10)

    def receive_truth(self, message):
        self.truth = message
        if self.odom is not None:
            self.trajectory.append({
                "truth_stamp_ns": stamp_ns(message.header.stamp), "truth_xy": xy(message.pose.pose.position),
                "odom_stamp_ns": stamp_ns(self.odom.header.stamp), "odom_xy": xy(self.odom.pose.pose.position),
                "map_xy": self.localized_position(),
            })

    def receive_odom(self, message):
        self.odom = message

    def receive_map(self, message):
        self.grid = message

    def receive_tf(self, message):
        for transform in message.transforms:
            if (transform.header.frame_id, transform.child_frame_id) == ("puppypi/map", "puppypi/odom"):
                self.map_to_odom = transform.transform

    def receive_graph(self, message):
        self.scan_ids, self.edges = pose_graph(message)

    def localized_position(self):
        transform = self.map_to_odom
        if transform is None or self.odom is None:
            return None
        x, y = xy(self.odom.pose.pose.position)
        angle = yaw_of(transform.rotation)
        return (transform.translation.x + x * cos(angle) - y * sin(angle),
                transform.translation.y + x * sin(angle) + y * cos(angle))

    def spin_for(self, seconds, ready=None):
        deadline = monotonic() + seconds
        while rclpy.ok() and monotonic() < deadline:
            if ready is not None and ready():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return ready is not None and ready()

    def ready(self):
        return (self.truth is not None and self.odom is not None and self.grid is not None
                and self.localized_position() is not None and bool(self.scan_ids)
                and self.command_pub.get_subscription_count() > 0)

    def drive(self, *, point=None, yaw=None):
        deadline = monotonic() + 35
        next_command = 0.0
        try:
            while rclpy.ok() and monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
                now = monotonic()
                if now < next_command:
                    continue
                next_command = now + 0.05
                pose = self.truth.pose.pose
                command = Twist()
                if point is not None:
                    dx, dy = point[0] - pose.position.x, point[1] - pose.position.y
                    remaining = hypot(dx, dy)
                    if remaining <= WAYPOINT_TOLERANCE:
                        return
                    heading = wrap(atan2(dy, dx) - yaw_of(pose.orientation))
                    if abs(heading) < 0.25:
                        command.linear.x = min(0.48, remaining) * cos(heading)
                else:
                    heading = wrap(yaw - yaw_of(pose.orientation))
                    if abs(heading) < 0.05:
                        return
                command.angular.z = max(-1.2, min(1.2, 2.8 * heading))
                self.command_pub.publish(command)
        finally:
            if rclpy.ok():
                self.command_pub.publish(Twist())
        raise RuntimeError(f"timed out driving to {point if point is not None else yaw}")

    def execute(self, route):
        if not self.spin_for(30, self.ready):
            raise RuntimeError("required SLAM map, graph, transform or simulator topics did not arrive")

        initial_truth = xy(self.truth.pose.pose.position)
        initial_odom = xy(self.odom.pose.pose.position)
        initial_map = self.localized_position()
        for waypoint in route["waypoints"][:-1]:
            self.drive(point=waypoint)
        late_scan_start = max(self.scan_ids) + 1
        self.drive(point=route["waypoints"][-1])
        self.drive(yaw=route["scenario"]["initial_pose"]["yaw"])
        self.spin_for(1.5)
        revisit = {
            "ground_truth_m": hypot(*(a - b for a, b in zip(xy(self.truth.pose.pose.position), initial_truth))),
            "odom_m": hypot(*(a - b for a, b in zip(xy(self.odom.pose.pose.position), initial_odom))),
            "slam_m": hypot(*(a - b for a, b in zip(self.localized_position(), initial_map))),
        }
        if revisit["ground_truth_m"] > 0.15:
            raise RuntimeError(f"the robot missed the start position by {revisit['ground_truth_m']:.3f} m")

        self.drive(point=route["overlap_waypoint"])
        self.spin_for(3)
        early_scans = set(sorted(self.scan_ids)[:12])
        links = sorted((a, b) for a, b in self.edges if a in early_scans and b >= late_scan_start and b - a >= 30)
        if len(self.scan_ids) < 45 or not self.edges:
            raise RuntimeError(f"too few graph vertices or edges for comparison: {len(self.scan_ids)}, {len(self.edges)}")
        if self.grid.header.frame_id != "puppypi/map" or not any(cell >= 0 for cell in self.grid.data):
            raise RuntimeError("SLAM did not publish a populated map")
        return {
            "passed": True, "revisit_error_m": revisit,
            "graph_vertex_count": len(self.scan_ids), "graph_edge_count": len(self.edges),
            "return_leg_first_scan_id": late_scan_start, "revisit_links": links,
        }


def write_json(path, document):
    path.write_text(json.dumps(document, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def drive_route(route, output):
    output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = SlamLoopTest()
    try:
        result = node.execute(route)
        write_json(output / "result.json", result)
        print(json.dumps(result, indent=2))
    except RuntimeError as error:
        write_json(output / "result.json", {"passed": False, "error": str(error)})
        raise
    finally:
        write_json(output / "trajectory.json", node.trajectory)
        write_json(output / "graph.json", {"scan_ids": sorted(node.scan_ids), "edges": sorted(node.edges)})
        if node.grid is not None:
            write_json(output / "map.json", message_to_ordereddict(node.grid))
        node.destroy_node()
        rclpy.try_shutdown()


def compare(output):
    runs = {name: json.loads((output / name / "result.json").read_text(encoding="utf-8"))
            for name in ("disabled", "enabled")}
    passed = (all(run["passed"] for run in runs.values())
              and not runs["disabled"]["revisit_links"] and bool(runs["enabled"]["revisit_links"]))
    summary = {"passed": passed, **runs}
    write_json(output / "comparison.json", summary)
    print(json.dumps(summary, indent=2))
    if not passed:
        raise SystemExit("expected a start-to-return graph constraint only with loop closure enabled")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    prepare = modes.add_parser("prepare")
    prepare.add_argument("route", type=Path)
    prepare.add_argument("--bridge-url", required=True)
    drive = modes.add_parser("drive")
    drive.add_argument("route", type=Path)
    drive.add_argument("--output", type=Path, required=True)
    comparison = modes.add_parser("compare")
    comparison.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.mode == "compare":
        compare(args.output)
        return

    route = json.loads(args.route.read_text(encoding="utf-8"))
    if args.mode == "prepare":
        with connect(args.bridge_url, open_timeout=3) as socket:
            robot = RobotClient(socket)
            robot.call("/sim/scenario", action="load", scenario=route["scenario"])
            robot.call("/sim/mapping_source", source="slam_toolbox")
            robot.call("/sim/resume")
    else:
        drive_route(route, args.output)


if __name__ == "__main__":
    main()
