"""Render both RViz presets and exercise the Nav2 pose tools on a simulated robot."""

import argparse
from contextlib import contextmanager, ExitStack
import json
from math import hypot
from pathlib import Path
import os
import signal
import subprocess
import sys
from time import monotonic, sleep

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path as RosPath
from websockets.sync.client import connect

from examples.nav2_prepare import call_service, export_map
from examples.nav2_smoke_test import Nav2SmokeTest
from examples.ros2_smoke_test import SmokeTest
from sim.experiments import source_revision


BRIDGE = "ws://127.0.0.1:9090"
WINDOW_SIZE = (1280, 960)
# Button centers in Humble's default toolbar layout at the configured window size and scale.
INITIAL_POSE_TOOL = (275, 42)
GOAL_TOOL = (410, 42)


@contextmanager
def process(output, name, *command):
    with (output / f"{name}.log").open("w", encoding="utf-8") as log:
        task = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            yield task
        finally:
            if task.poll() is None:
                task.send_signal(signal.SIGINT)
                try:
                    task.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(task.pid, signal.SIGKILL)
                    task.wait()


@contextmanager
def node(create):
    rclpy.init()
    instance = create()
    try:
        yield instance
    finally:
        instance.destroy_node()
        rclpy.try_shutdown()


def prepare(scenario, source):
    deadline = monotonic() + 10
    while True:
        try:
            socket = connect(BRIDGE, open_timeout=1)
        except OSError:
            if monotonic() >= deadline:
                raise
            sleep(0.1)
        else:
            break
    with socket:
        call_service(socket, "/sim/scenario", {"action": "load", "scenario": scenario})
        call_service(socket, "/sim/mapping_source", {"source": source})


def rviz_window(task):
    window = subprocess.check_output(
        ["timeout", "20", "xdotool", "search", "--sync", "--onlyvisible", "--all", "--pid", str(task.pid),
         "--name", "RViz"],
        text=True,
    ).splitlines()[-1]
    subprocess.run(["xdotool", "windowmove", window, "0", "0", "windowsize", window,
                    *map(str, WINDOW_SIZE), "windowfocus", "--sync", window], check=True, timeout=10)
    return window


def capture(output, name, window):
    subprocess.run(["import", "-window", window, str(output / f"{name}.png")], check=True, timeout=10)


def subscribers(probe, topic):
    return {endpoint.node_name for endpoint in probe.get_subscriptions_info_by_topic(topic)}


def tf_listeners(probe, tf_topic, static_topic):
    return {name for name in subscribers(probe, tf_topic) & subscribers(probe, static_topic)
            if name.startswith("transform_listener_impl_")}


def rviz_subscribed(probe, display_topics, tf_topics, existing_listeners):
    return (all("rviz" in subscribers(probe, topic) for topic in display_topics)
            and bool(tf_listeners(probe, *tf_topics) - existing_listeners))


def run_slam(output, scenario):
    prepare(scenario, "slam_toolbox")
    with ExitStack() as stack:
        stack.enter_context(process(output, "slam-adapter", sys.executable, "-m", "examples.ros2_adapter",
                                    "--url", BRIDGE, "--namespace", "puppypi"))
        stack.enter_context(process(output, "slam-toolbox", "ros2", "launch", "examples/slam_toolbox_sim.launch.py"))
        probe = stack.enter_context(node(lambda: SmokeTest(False)))
        result = probe.execute(require_map=True, bridge_url=BRIDGE)
        display_topics = ["/puppypi/map", "/puppypi/scan"]
        tf_topics = ["/puppypi/tf", "/puppypi/tf_static"]
        existing_listeners = tf_listeners(probe, *tf_topics)
        rviz = stack.enter_context(process(output, "slam-rviz", "rviz2", "-d", "examples/puppypi-slam.rviz",
                                           "--ros-args", "-p", "use_sim_time:=true", "-r", "/tf:=/puppypi/tf",
                                           "-r", "/tf_static:=/puppypi/tf_static"))
        window = rviz_window(rviz)
        if not probe.spin_until(lambda: rviz_subscribed(probe, display_topics, tf_topics, existing_listeners), 10):
            raise RuntimeError("RViz did not subscribe to the SLAM map, laser scan and TF")
        sleep(1)
        capture(output, "slam", window)
        return {"subscribed_topics": display_topics + tf_topics, "odom_command_delta_m": result["odom_command_delta_m"],
                "screenshot": "slam.png"}


def drag(tool, points):
    tool_x, tool_y = map(str, tool)
    x, y, end_x, end_y = map(str, points)
    subprocess.run(["xdotool", "mousemove", tool_x, tool_y, "click", "1", "sleep", "0.2",
                    "mousemove", x, y, "sleep", "0.1", "mousedown", "1", "mousemove", end_x, end_y,
                    "sleep", "0.15", "mouseup", "1"], check=True, timeout=5)


def screen_projection(probe):
    """Recover RViz's screen-to-map projection from three GUI pose samples."""
    center_x, center_y = WINDOW_SIZE[0] * 2 // 3, WINDOW_SIZE[1] // 2
    stride = 55

    def sample(x, y):
        probe.pose_from_gui = None
        drag(INITIAL_POSE_TOOL, (x, y, x + 18, y))
        probe.wait_for(lambda: probe.pose_from_gui is not None, 8, "pose published by RViz")
        position = probe.pose_from_gui.pose.pose.position
        return position.x, position.y

    x0, y0 = sample(center_x, center_y)
    xx, yx = sample(center_x + stride, center_y)
    xy, yy = sample(center_x, center_y + stride)
    ux, uy = xx - x0, yx - y0
    vx, vy = xy - x0, yy - y0
    determinant = ux * vy - uy * vx
    if not 0.1 < abs(determinant) < 10:
        raise RuntimeError(f"could not determine the RViz top-down projection ({determinant:.3f})")

    def project(x, y):
        dx, dy = x - x0, y - y0
        return (round(center_x + stride * (vy * dx - vx * dy) / determinant),
                round(center_y + stride * (ux * dy - uy * dx) / determinant))

    return project


class Nav2RvizProbe(Nav2SmokeTest):
    def __init__(self):
        super().__init__()
        self.pose_from_gui = self.goal_from_gui = self.plan = self.goal_status = None
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose",
                                 lambda msg: setattr(self, "pose_from_gui", msg), 10)
        self.create_subscription(PoseStamped, "/goal_pose", lambda msg: setattr(self, "goal_from_gui", msg), 10)
        self.create_subscription(RosPath, "/plan", lambda msg: setattr(self, "plan", msg), 10)
        self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status",
                                 lambda msg: setattr(self, "goal_status", msg), 10)

    def gui_arrival(self):
        return self.goal_status is not None and any(
            status.status == GoalStatus.STATUS_SUCCEEDED for status in self.goal_status.status_list
        )


def run_nav2(output, scenario):
    map_dir = output / "warehouse"
    export_map(scenario, map_dir)
    prepare(scenario, "amcl")
    with ExitStack() as stack:
        stack.enter_context(process(output, "nav2-adapter", sys.executable, "-m", "examples.ros2_adapter",
                                    "--url", BRIDGE))
        stack.enter_context(process(output, "nav2-bringup", "ros2", "launch", "examples/nav2_sim.launch.py",
                                    f"map:={map_dir / 'map.yaml'}"))
        probe = stack.enter_context(node(Nav2RvizProbe))
        probe.wait_for_active(probe.amcl_state, "AMCL lifecycle")
        display_topics = ["/map", "/global_costmap/costmap", "/scan", "/plan"]
        tf_topics = ["/tf", "/tf_static"]
        existing_listeners = tf_listeners(probe, *tf_topics)
        rviz = stack.enter_context(process(output, "nav2-rviz", "rviz2", "-d", "examples/puppypi-nav2.rviz",
                                           "--ros-args", "-p", "use_sim_time:=true"))
        window = rviz_window(rviz)
        probe.wait_for(lambda: probe.map is not None and rviz_subscribed(probe, display_topics, tf_topics, existing_listeners),
                       20, "saved map and RViz subscriptions")
        sleep(1)
        capture(output, "nav2-before-pose", window)
        try:
            project = screen_projection(probe)
        except RuntimeError:
            capture(output, "nav2-pose-error", window)
            raise
        initial = scenario["initial_pose"]
        x, y = initial["x"], initial["y"]
        probe.pose_from_gui = probe.amcl = None
        drag(INITIAL_POSE_TOOL, (*project(x, y), *project(x + 0.4, y)))
        probe.wait_for(lambda: probe.pose_from_gui is not None, 8, "RViz initial pose")
        initial_error = probe.distance(probe.pose_from_gui.pose.pose.position, x, y)
        if probe.pose_from_gui.header.frame_id != "map" or initial_error > 0.15:
            raise RuntimeError(f"RViz initial pose missed the starting position by {initial_error:.3f} m")
        probe.wait_for(lambda: probe.amcl is not None and probe.distance(probe.amcl.pose.pose.position, x, y) < 0.35,
                       20, "AMCL estimate corresponding to the RViz pose")

        probe.wait_for_active(probe.navigator_state, "Nav2 navigator lifecycle")
        goal_x, goal_y = -1.5, -0.8
        drag(GOAL_TOOL, (*project(goal_x, goal_y), *project(goal_x + 0.4, goal_y)))
        probe.wait_for(lambda: probe.goal_from_gui is not None and probe.plan is not None and len(probe.plan.poses) > 1,
                       20, "RViz goal and Nav2 path")
        goal = probe.goal_from_gui.pose.position
        if probe.goal_from_gui.header.frame_id != "map" or hypot(goal.x - goal_x, goal.y - goal_y) > 0.18:
            raise RuntimeError(f"RViz goal missed the selected position: ({goal.x:.3f}, {goal.y:.3f})")
        sleep(0.3)
        capture(output, "nav2-plan", window)
        probe.wait_for(probe.gui_arrival, 45, "successful navigation from RViz goal")
        error = probe.distance(probe.odom_position(), goal.x, goal.y)
        if error > 0.45:
            raise RuntimeError(f"simulated robot stopped {error:.3f} m from the RViz goal")
        return {"subscribed_topics": display_topics + tf_topics, "initial_pose_error_m": initial_error,
                "goal_xy_m": [goal.x, goal.y],
                "arrival_error_m": error, "screenshot": "nav2-plan.png"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("runs/rviz-validation"))
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    report = {"passed": False, "revision": source_revision(), "ros_distro": os.environ.get("ROS_DISTRO")}
    try:
        with process(output, "simulator", sys.executable, "-m", "sim"):
            slam = json.loads(Path("validation/slam-loop-warehouse.json").read_text(encoding="utf-8"))["scenario"]
            warehouse = json.loads(Path("validation/nav2-warehouse.json").read_text(encoding="utf-8"))
            report["slam"] = run_slam(output, slam)
            report["nav2"] = run_nav2(output, warehouse)
            report["passed"] = True
    except Exception as error:
        report["error"] = str(error)
        raise
    finally:
        summary = json.dumps(report, indent=2)
        (output / "report.json").write_text(summary + "\n", encoding="utf-8")
        print(summary)


if __name__ == "__main__":
    main()
