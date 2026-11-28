"""Grid planning and velocity tracking for the virtual navigation action server."""

from heapq import heappop, heappush
from itertools import count
from math import atan2, cos, hypot, sin

from sim.engine import TICK, Planar, clamp, number

RESOLUTION = 0.24
STEPS = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1))


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def goal_pose(message):
    if not isinstance(message, dict):
        raise ValueError("a PoseStamped object is required")
    header = message.get("header", {})
    if not isinstance(header, dict) or header.get("frame_id", "map") not in ("", "map", "odom", "world"):
        raise ValueError("use the map, odom or world frame")
    pose = message.get("pose", message)
    if not isinstance(pose, dict):
        raise ValueError("pose must be an object")
    position = pose.get("position", pose)
    rotation = pose.get("orientation", {})
    if not isinstance(position, dict) or not isinstance(rotation, dict):
        raise ValueError("position and orientation must be objects")
    x = number(position.get("x"), -7, 7)
    y = number(position.get("y"), -5, 5)
    quaternion = [number(rotation.get(key, 1 if key == "w" else 0), -1, 1) for key in "xyzw"]
    if x is None or y is None or None in quaternion:
        raise ValueError("invalid pose coordinates or quaternion")
    qx, qy, qz, qw = quaternion
    yaw = atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return Planar(x, y, yaw)


def plan(start, goal, boxes):
    def valid(x, y):
        return -6.7 < x < 6.7 and -4.7 < y < 4.7 and not any(box.touches(x, y, 0.68) for box in boxes)

    def cell(x, y):
        return round(x / RESOLUTION), round(y / RESOLUTION)

    def clear(node):
        return valid(node[0] * RESOLUTION, node[1] * RESOLUTION)

    begin, end = cell(start.x, start.y), cell(goal.x, goal.y)
    if not valid(goal.x, goal.y) or not clear(end):
        raise ValueError("goal is outside the reachable floor or too close to an obstacle")
    queue = [(0.0, 0, begin)]
    order = count(1)
    previous = {begin: None}
    cost = {begin: 0.0}
    visited = set()
    while queue:
        _, _, here = heappop(queue)
        if here in visited:
            continue
        visited.add(here)
        if here == end:
            path = [(goal.x, goal.y)]
            while previous[here] is not None:
                path.append((here[0] * RESOLUTION, here[1] * RESOLUTION))
                here = previous[here]
            return list(reversed(path))
        for dx, dy in STEPS:
            nxt = here[0] + dx, here[1] + dy
            if nxt in visited or not clear(nxt):
                continue
            if dx and dy and not (clear((nxt[0], here[1])) and clear((here[0], nxt[1]))):
                continue
            score = cost[here] + hypot(dx, dy)
            if score >= cost.get(nxt, float("inf")):
                continue
            cost[nxt] = score
            previous[nxt] = here
            heappush(queue, (score + hypot(end[0] - nxt[0], end[1] - nxt[1]), next(order), nxt))
    raise ValueError("no collision-free route to the goal")


class Navigator:
    def __init__(self, sim, goals):
        self.sim = sim
        self.goals = goals
        self.remaining = list(goals)
        self.started = sim.ticks
        self.path = []
        self.index = 0
        self.goal = self.remaining.pop(0)
        self.path = plan(sim.truth, self.goal, sim.boxes)
        self.boxes = sim.boxes
        self.stalled = 0
        self.last_pose = (sim.truth.x, sim.truth.y)

    def update(self):
        truth = self.sim.truth
        if self.boxes is not self.sim.boxes:
            self.path = plan(truth, self.goal, self.sim.boxes)
            self.boxes = self.sim.boxes
            self.index = self.stalled = 0
        last_point = self.index == len(self.path) - 1
        x, y = self.path[self.index]
        distance = hypot(x - truth.x, y - truth.y)
        if last_point and distance < 0.095:
            angle = wrap(self.goal.yaw - truth.yaw)
            if abs(angle) > 0.09:
                return Planar(yaw=clamp(angle * 2.7, -1.35, 1.35)), False
            if not self.remaining:
                return Planar(), True
            self.goal = self.remaining.pop(0)
            self.path = plan(truth, self.goal, self.sim.boxes)
            self.index = 0
            return Planar(), False
        if not last_point and distance < 0.14:
            self.index += 1
            x, y = self.path[self.index]
            distance = hypot(x - truth.x, y - truth.y)
        angle = wrap(atan2(y - truth.y, x - truth.x) - truth.yaw)
        delta = hypot(truth.x - self.last_pose[0], truth.y - self.last_pose[1])
        self.last_pose = truth.x, truth.y
        self.stalled = self.stalled + 1 if delta < 0.0006 and abs(angle) < 0.4 else 0
        if self.stalled > 100 or (self.sim.ticks - self.started) * TICK > 180:
            raise ValueError("navigation stopped before reaching the goal")
        speed = min(0.58, 2.4 * distance) * max(0, cos(angle)) if abs(angle) < 1.10 else 0
        return Planar(x=speed, yaw=clamp(angle * 3.0, -1.55, 1.55)), False

    def path_message(self, header):
        positions = self.path[self.index:]
        return {
            "header": header,
            "poses": [{"header": header, "pose": Planar(x, y).pose()} for x, y in positions],
        }
