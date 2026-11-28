"""Exercise native Nav2 navigation and recovery in ROS 2 Humble."""

import argparse
import json
from math import ceil, cos, floor, hypot, sin
from pathlib import Path
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose, Wait
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from websockets.sync.client import connect

from examples.nav2_prepare import call_service


class Nav2SmokeTest(Node):
    def __init__(self):
        super().__init__("puppypi_nav2_smoke_test", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.odom = self.amcl = self.map = self.costmap = self.feedback = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", lambda message: setattr(self, "map", message), latched)
        self.create_subscription(OccupancyGrid, "/global_costmap/costmap",
                                 lambda message: setattr(self, "costmap", message), latched)
        self.create_subscription(Odometry, "/odom", lambda message: setattr(self, "odom", message), 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose",
                                 lambda message: setattr(self, "amcl", message), latched)
        self.initial_pose = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.amcl_state = self.create_client(GetState, "/amcl/get_state")
        self.navigator_state = self.create_client(GetState, "/bt_navigator/get_state")
        self.planner = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.navigator = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.wait_behavior = ActionClient(self, Wait, "/wait")

    def wait_for(self, predicate, timeout, label):
        deadline = monotonic() + timeout
        while rclpy.ok() and monotonic() < deadline:
            if predicate():
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        raise RuntimeError(f"timed out waiting for {label}")

    def result_of(self, future, timeout, label):
        self.wait_for(future.done, timeout, label)
        return future.result()

    def pose(self, x, y, yaw=0.0):
        message = PoseStamped()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x = float(x)
        message.pose.position.y = float(y)
        message.pose.orientation.z = sin(yaw / 2)
        message.pose.orientation.w = cos(yaw / 2)
        return message

    def publish_initial_pose(self, initial):
        pose = self.pose(initial["x"], initial["y"], initial["yaw"])
        message = PoseWithCovarianceStamped()
        message.header = pose.header
        message.pose.pose = pose.pose
        covariance = [0.0] * 36
        covariance[0] = covariance[7] = 0.01
        covariance[35] = 0.0025
        message.pose.covariance = covariance
        self.initial_pose.publish(message)

    @staticmethod
    def distance(position, x, y):
        return hypot(position.x - x, position.y - y)

    def start_goal(self, client, goal, label, feedback=None):
        self.wait_for(client.server_is_ready, 30, f"{label} action server")
        handle = self.result_of(client.send_goal_async(goal, feedback_callback=feedback), 10, f"{label} acceptance")
        if not handle.accepted:
            raise RuntimeError(f"{label} goal was rejected")
        return handle

    def successful_result(self, handle, timeout, label):
        reply = self.result_of(handle.get_result_async(), timeout, f"{label} result")
        if reply.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"{label} returned status {reply.status}")
        return reply.result

    def odom_position(self):
        return self.odom.pose.pose.position

    def wait_for_active(self, client, label):
        future = None
        next_request = 0.0

        def active():
            nonlocal future, next_request
            if future is not None and future.done():
                if future.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                    return True
                future = None
            if future is None and client.service_is_ready() and monotonic() >= next_request:
                future = client.call_async(GetState.Request())
                next_request = monotonic() + 0.5
            return False

        self.wait_for(active, 45, f"active {label}")

    def localize(self, initial):
        self.wait_for_active(self.amcl_state, "AMCL lifecycle")
        self.wait_for(lambda: self.odom is not None and self.map is not None
                      and self.initial_pose.get_subscription_count() > 0
                      and self.get_clock().now().nanoseconds > 0, 45, "map, odometry and AMCL subscriber")
        if self.map.header.frame_id != "map" or 0 not in self.map.data or 100 not in self.map.data:
            raise RuntimeError("map_server did not publish the saved occupancy grid")
        next_publish = 0.0

        def localized():
            nonlocal next_publish
            if self.amcl is not None:
                return True
            if monotonic() >= next_publish:
                self.publish_initial_pose(initial)
                next_publish = monotonic() + 1
            return False

        self.wait_for(localized, 20, "AMCL position estimate")
        error = self.distance(self.amcl.pose.pose.position, initial["x"], initial["y"])
        if self.amcl.header.frame_id != "map" or error > 0.35:
            raise RuntimeError(f"AMCL initial position differs by {error:.3f} m")
        self.wait_for(lambda: self.costmap is not None and any(0 < cell < 100 for cell in self.costmap.data),
                      25, "inflated global costmap")
        return error

    def navigate(self, x, y):
        goal = NavigateToPose.Goal(pose=self.pose(x, y))
        self.feedback = None
        return self.start_goal(self.navigator, goal, "NavigateToPose", self.receive_feedback)

    def receive_feedback(self, message):
        self.feedback = message.feedback

    def wait_for_stop(self):
        def stationary():
            twist = self.odom.twist.twist
            return hypot(twist.linear.x, twist.linear.y) < 0.02 and abs(twist.angular.z) < 0.02

        self.wait_for(stationary, 4, "stationary odometry")

    def execute(self, initial):
        initial_error = self.localize(initial)
        self.wait_for_active(self.navigator_state, "Nav2 navigator lifecycle")
        arrival_x, target_y = -1.5, -0.8
        request = ComputePathToPose.Goal(goal=self.pose(arrival_x, target_y), planner_id="GridBased")
        plan = self.start_goal(self.planner, request, "ComputePathToPose")
        path = self.successful_result(plan, 20, "ComputePathToPose").path
        if path.header.frame_id != "map" or len(path.poses) < 2:
            raise RuntimeError("Nav2 returned an empty path or incorrect frame")

        arrival = self.navigate(arrival_x, target_y)
        self.successful_result(arrival, 50, "NavigateToPose arrival")
        arrival_feedback = self.feedback is not None
        arrival_error = self.distance(self.odom_position(), arrival_x, target_y)
        if not arrival_feedback or arrival_error > 0.45:
            raise RuntimeError(f"invalid arrival feedback or position error: {arrival_error:.3f} m")

        start = self.odom_position()
        cancellation = self.navigate(2.0, target_y)
        cancelled_result = cancellation.get_result_async()

        def moved_with_feedback():
            return self.feedback is not None and self.distance(self.odom_position(), start.x, start.y) > 0.10

        self.wait_for(lambda: cancelled_result.done() or moved_with_feedback(), 15, "motion and feedback before cancel")
        if cancelled_result.done():
            raise RuntimeError(f"navigation ended before cancellation with status {cancelled_result.result().status}")
        response = self.result_of(cancellation.cancel_goal_async(), 10, "cancel acceptance")
        if not response.goals_canceling:
            raise RuntimeError("Nav2 did not accept cancellation")
        result = self.result_of(cancelled_result, 15, "canceled result")
        if result.status != GoalStatus.STATUS_CANCELED:
            raise RuntimeError(f"navigation returned {result.status} after cancellation")
        self.wait_for_stop()

        wait_goal = Wait.Goal()
        wait_goal.time.nanosec = 250_000_000
        recovery = self.start_goal(self.wait_behavior, wait_goal, "Wait behavior")
        self.successful_result(recovery, 10, "Wait behavior")
        return {
            "passed": True,
            "amcl_initial_error_m": initial_error,
            "inflated_costmap": True,
            "plan_pose_count": len(path.poses),
            "arrival_error_m": arrival_error,
            "navigation_feedback": arrival_feedback,
            "navigation_cancelled": True,
            "stopped_after_cancel": True,
            "wait_behavior_succeeded": True,
        }

    def lethal_cost_near(self, x, y):
        grid = self.costmap
        info = grid.info
        origin = info.origin.position
        col = floor((x - origin.x) / info.resolution)
        row = floor((y - origin.y) / info.resolution)
        cells = ceil(0.15 / info.resolution)
        return any(grid.data[r * info.width + c] == 100
                   for r in range(max(0, row - cells), min(info.height, row + cells + 1))
                   for c in range(max(0, col - cells), min(info.width, col + cells + 1)))

    def execute_recovery(self, initial, bridge_url):
        initial_error = self.localize(initial)
        self.wait_for_active(self.navigator_state, "Nav2 navigator lifecycle")
        goal_x, center_y = 0.5, -1.3
        barrier_x, barrier_size = -1.7, 1.4
        barrier_front = barrier_x - barrier_size / 2
        if self.lethal_cost_near(barrier_front, center_y):
            raise RuntimeError("recovery corridor is already blocked")

        start_x = self.odom_position().x
        goal = self.navigate(goal_x, center_y)
        result = goal.get_result_async()
        self.wait_for(lambda: result.done() or (self.feedback is not None and self.odom_position().x - start_x >= 0.12),
                      20, "forward motion before placing the barrier")
        if result.done():
            raise RuntimeError(f"navigation ended before barrier placement with status {result.result().status}")
        baseline = self.feedback.number_of_recoveries

        barrier = (("recovery-barrier-south", -1.95), ("recovery-barrier-north", -0.65))
        seen_lethal_cost = False

        def recovery_observed():
            nonlocal seen_lethal_cost
            seen_lethal_cost |= self.lethal_cost_near(barrier_front, center_y)
            return (seen_lethal_cost and self.feedback is not None
                    and self.feedback.number_of_recoveries > baseline)

        with connect(bridge_url, open_timeout=3) as socket:
            try:
                for identity, y in barrier:
                    call_service(socket, "/sim/fixtures", {
                        "id": identity, "kind": "obstacle", "color": "red",
                        "x": barrier_x, "y": y, "size": barrier_size,
                    })
                self.wait_for(lambda: result.done() or recovery_observed(), 45,
                              "lethal obstacle cost and Nav2 recovery feedback")
                if result.done():
                    raise RuntimeError(f"navigation ended before recovery with status {result.result().status}")
                recoveries_during_blockage = self.feedback.number_of_recoveries - baseline
            finally:
                for identity, _ in barrier:
                    call_service(socket, "/sim/fixtures", {"id": identity, "remove": True})

        self.wait_for(lambda: result.done() or not self.lethal_cost_near(barrier_front, center_y),
                      20, "cleared barrier cells after removal")
        reply = self.result_of(result, 60, "original navigation goal after removing the barrier")
        if reply.status != GoalStatus.STATUS_SUCCEEDED or self.lethal_cost_near(barrier_front, center_y):
            raise RuntimeError(f"navigation did not recover after barrier removal (status {reply.status})")
        self.wait_for_stop()
        error = self.distance(self.odom_position(), goal_x, center_y)
        if error > 0.45:
            raise RuntimeError(f"recovery navigation stopped {error:.3f} m from the goal")
        return {
            "passed": True,
            "amcl_initial_error_m": initial_error,
            "barrier_observed_in_costmap": seen_lethal_cost,
            "recoveries_during_blockage": recoveries_during_blockage,
            "original_goal_succeeded": True,
            "arrival_error_m": error,
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--recovery-bridge-url", help="Run the corridor recovery case against this simulator")
    args = parser.parse_args()
    initial = json.loads(args.scenario.read_text(encoding="utf-8"))["initial_pose"]
    rclpy.init()
    node = Nav2SmokeTest()
    try:
        if args.recovery_bridge_url:
            result = node.execute_recovery(initial, args.recovery_bridge_url)
        else:
            result = node.execute(initial)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
