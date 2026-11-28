"""Small scan-to-grid mapper for stand-alone experiments."""

from dataclasses import replace
from math import cos, floor, sin
from pathlib import Path
from typing import Literal, Protocol

from sim.engine import GRID_HEIGHT, GRID_RESOLUTION, GRID_WIDTH, GRID_X, GRID_Y, Simulator, header, transform, vector
from sim.navigation import wrap

LocalizationSource = Literal["scan_match", "ground_truth", "slam_toolbox", "amcl"]


# TODO(L3-04): Wire source selection to TF authority and add ROS occupancy grid import and export.
class MappingSession(Protocol):
    def select_source(self, source: LocalizationSource) -> None: ...

    def load(self, source: Path) -> dict: ...

    def save(self, grid: dict, destination: Path) -> None: ...


class ScanMapper:
    def __init__(self, sim, known_map=False):
        self.pose = replace(sim.odom)
        self.previous_odom = replace(sim.odom)
        self.grid = [None] * (GRID_WIDTH * GRID_HEIGHT)
        self.load_time = None
        self.frames = 0
        self.known_map = known_map
        if known_map:
            for index in range(len(self.grid)):
                x = GRID_X + (index % GRID_WIDTH + 0.5) * GRID_RESOLUTION
                y = GRID_Y + (index // GRID_WIDTH + 0.5) * GRID_RESOLUTION
                self.grid[index] = 25 if any(box.touches(x, y, 0.07) for box in sim.boxes) else -25

    def observe(self, odom, scan):
        estimate = self.pose
        old = self.previous_odom
        delta_x, delta_y = odom.x - old.x, odom.y - old.y
        moving = abs(delta_x) + abs(delta_y) + abs(wrap(odom.yaw - old.yaw)) > 0.0001
        shift = estimate.yaw - old.yaw
        estimate.x += delta_x * cos(shift) - delta_y * sin(shift)
        estimate.y += delta_x * sin(shift) + delta_y * cos(shift)
        estimate.yaw = wrap(estimate.yaw + wrap(odom.yaw - old.yaw))
        self.previous_odom = replace(odom)

        if self.frames >= 3 and self.frames % 2 == 1 and moving:
            hits = [
                (scan["angle_min"] + i * scan["angle_increment"], value)
                for i, value in enumerate(scan["ranges"])
                if i % 5 == 0 and value is not None and value < scan["range_max"] - 0.01
            ]
            if len(hits) >= 8:
                self.match(hits)
        if not self.known_map:
            Simulator.integrate_scan(self, scan, position=estimate)
        self.frames += 1

    def match(self, hits):
        pose = self.pose
        best = float("-inf")
        correction = 0.0, 0.0, 0.0
        for yaw in (0.0, -0.048, 0.048, -0.096, 0.096):
            offsets = [(distance * cos(angle + pose.yaw + yaw), distance * sin(angle + pose.yaw + yaw)) for angle, distance in hits]
            for dx in (0.0, -0.10, 0.10):
                for dy in (0.0, -0.10, 0.10):
                    score = -10 * (abs(dx) + abs(dy)) - 28 * abs(yaw)
                    for ex, ey in offsets:
                        x = floor((pose.x + dx + ex - GRID_X) / GRID_RESOLUTION)
                        y = floor((pose.y + dy + ey - GRID_Y) / GRID_RESOLUTION)
                        if 0 <= x < GRID_WIDTH and 0 <= y < GRID_HEIGHT:
                            score += (self.grid[y * GRID_WIDTH + x] or 0) / 12
                    if score > best:
                        best = score
                        correction = dx, dy, yaw
        dx, dy, yaw = correction
        pose.x += dx
        pose.y += dy
        pose.yaw = wrap(pose.yaw + yaw)

    trace = Simulator.trace

    def map(self, stamp):
        if self.load_time is None:
            self.load_time = header(stamp, "map")["stamp"]
        return Simulator.make_grid(stamp, "map", self.grid, self.load_time)

    def tf(self, stamp, odom):
        angle = wrap(self.pose.yaw - odom.yaw)
        x = self.pose.x - (odom.x * cos(angle) - odom.y * sin(angle))
        y = self.pose.y - (odom.x * sin(angle) + odom.y * cos(angle))
        return transform(stamp, "map", "odom", vector(x, y), angle)
